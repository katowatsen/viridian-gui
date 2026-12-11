#include "Protocol.h"
#include <ArduinoJson.h>
#include <Wire.h>
#include "../config/BoardConfig.h"
#include "../lookup/LaserCalibration.h"
#if CFG_FAST_CAPTURE
#include "../drivers/FastCapture.h"
#endif

namespace {
float r(float x, float scale) { return isnan(x) ? 0.0f : roundf(x * scale) / scale; }

// Each line goes out in a single write. Serialising straight into Serial writes one
// byte at a time, and on the ESP32-S3's USB serial every byte is then flushed as its
// own USB packet; the 64-byte TX FIFO backs up, writes time out, and bytes are lost
// mid-line. A line that is dropped is dropped whole, never sent in part.
// `droppable` lines (telemetry, resent every 100 ms) are skipped while the FIFO still
// holds the previous one, so a host that is slow to read cannot stall the control loop.
bool emit(JsonDocument &doc, bool droppable = false) {
    static char buf[2048];  // hello with the 36-row calibration table is over 1 kB
    size_t n = measureJson(doc);
    if (n + 1 > sizeof(buf)) return false;
    serializeJson(doc, buf, sizeof(buf));
    buf[n++] = '\n';
    if (droppable && Serial.availableForWrite() < cfg::SERIAL_TX_FIFO_BYTES) return false;
    return Serial.write(reinterpret_cast<const uint8_t *>(buf), n) == n;
}

bool num(JsonDocument &doc, const char *key, float &out) {
    JsonVariant v = doc[key];
    if (!v.is<float>()) return false;
    out = v.as<float>();
    return !isnan(out) && !isinf(out);
}
}

Protocol::Protocol(Laser &laser, TEC &tec, TIA &tia, Stage &stage, Sweep &sweep, Safety &safety)
    : _laser(laser), _tec(tec), _tia(tia), _stage(stage), _sweep(sweep), _safety(safety),
      _len(0), _overflow(false) {}

void Protocol::poll() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (_len > 0 && !_overflow) {
                _line[_len] = '\0';
                handleLine(_line);
            }
            _len = 0;
            _overflow = false;
        } else if (_len < sizeof(_line) - 1) {
            _line[_len++] = c;
        } else {
            _overflow = true;
        }
    }

    if (!_safety.hostAlive() || !Serial) return;
    Sweep::Point p;
    if (_sweep.takePoint(p)) {
        JsonDocument doc;
        doc["t"] = "pt";
        doc["i"] = p.index;
        doc["n"] = p.count;
        doc["ang"] = r(p.angle, 10000);
        doc["shg_uw"] = r(p.shg_uW, 10000);
        doc["shg_v"] = r(p.shg_V, 100000);
        doc["pmw"] = r(p.pump_mW, 100);
        emit(doc);
    }
    Sweep::Done d;
    if (_sweep.takeDone(d)) {
        JsonDocument doc;
        if (d.mode == Sweep::PEAK) {
            doc["t"] = "peak.done";
            doc["aborted"] = d.aborted;
            doc["ang"] = r(d.peakAngle, 10000);
            doc["shg_uw"] = r(d.peak_uW < 0 ? 0 : d.peak_uW, 10000);
            doc["zeroed"] = d.zeroed;
        } else {
            doc["t"] = "sweep.done";
            doc["aborted"] = d.aborted;
        }
        emit(doc);
    }
}

void Protocol::reply(long id, const char *error) {
    JsonDocument doc;
    if (error) {
        doc["t"] = "err";
        doc["id"] = id;
        doc["msg"] = error;
    } else {
        doc["t"] = "ack";
        doc["id"] = id;
    }
    emit(doc);
}

void Protocol::handleLine(const char *line) {
    JsonDocument doc;
    if (deserializeJson(doc, line) != DeserializationError::Ok) return;
    const char *c = doc["c"] | "";
    long id = doc["id"] | 0L;
    if (c[0] == '\0') return;
    _safety.hostSeen();

    const char *err = nullptr;
    const bool busy = _sweep.mode() != Sweep::IDLE;
    float a = 0, b = 0, k = 0;

    if (!strcmp(c, "heartbeat")) {
        // nothing else to do
    } else if (!strcmp(c, "hello")) {
        sendHello();
    } else if (!strcmp(c, "laser.set")) {
        // ma = current from the calibration table, or v = DAC voltage directly (for
        // recalibrating): v is turned into the table current whose DAC voltage it is.
        if (num(doc, "v", a)) {
            if (!(a >= 0.0f && a <= lasercal::currentToDacVolts(_laser.maxCurrent_mA()) + 1e-4f))
                err = "v must be 0 to the DAC voltage of the current limit";
            else if (_safety.faults()) err = "fault active";
            else err = _laser.setTarget(lasercal::dacVoltsToCurrent(a));
        } else if (!num(doc, "ma", a)) err = "missing ma or v";
        else if (_safety.faults()) err = "fault active";
        else err = _laser.setTarget(a);
#if CFG_FAST_CAPTURE
    } else if (!strcmp(c, "cap.arm")) {
        // Capture Vs+/Vs- at 100 us around the next ramp end (laser.set or laser.off ramp).
        float pre = doc["pre_ms"] | 30.0f, post = doc["post_ms"] | 170.0f;
        if (!(pre >= 1 && post >= 1 && (pre + post) * 1000 / fastcap::BIN_US <= fastcap::MAX_BINS)) err = "capture too long for MAX_BINS";
        else {
            fastcap::arm.preUs = pre * 1000;
            fastcap::arm.postUs = post * 1000;
            fastcap::arm.armed = true;
        }
    } else if (!strcmp(c, "tec.off")) {
        _tec.setHostOff(true);
    } else if (!strcmp(c, "tec.on")) {
        _tec.setHostOff(false);
#endif
    } else if (!strcmp(c, "laser.cal")) {
        if (!doc["on"].is<bool>()) err = "missing on";
        else _laser.setCalMode(doc["on"].as<bool>());
    } else if (!strcmp(c, "laser.off")) {
        _laser.rampDown();
    } else if (!strcmp(c, "temp.set")) {
        err = num(doc, "degc", a) ? _tec.setTemperature(a) : "missing degc";
    } else if (!strcmp(c, "pid.set")) {
        if (!num(doc, "kp", a) || !num(doc, "ki", b) || !num(doc, "kd", k)) err = "missing gains";
        else if (a < 0 || b < 0 || k < 0) err = "gains must be >= 0";
        else _tec.setGains(a, b, k);
    } else if (!strcmp(c, "stage.jog")) {
        if (busy) err = "sweep in progress";
        else err = num(doc, "deg", a) ? _stage.jog(a) : "missing deg";
    } else if (!strcmp(c, "stage.goto")) {
        if (busy) err = "sweep in progress";
        else err = num(doc, "deg", a) ? _stage.moveTo(a, cfg::STAGE_JOG_SPEED_DEG_S) : "missing deg";
    } else if (!strcmp(c, "stage.zero")) {
        err = busy ? "sweep in progress" : _stage.setZeroHere();
    } else if (!strcmp(c, "stage.home")) {
        if (busy) err = "sweep in progress";
        else _stage.home();
    } else if (!strcmp(c, "sweep.start") || !strcmp(c, "peak.start")) {
        float step = 0, speed = 0, dwell = 0;
        if (!num(doc, "start", a) || !num(doc, "stop", b) || !num(doc, "step", step) ||
            !num(doc, "speed", speed) || !num(doc, "dwell_ms", dwell)) {
            err = "missing sweep parameter";
        } else if (dwell < 0) {
            err = "dwell must be 50-60000 ms";
        } else {
            bool peak = c[0] == 'p';
            bool zero = doc["zero"] | false;
            err = _sweep.start(peak ? Sweep::PEAK : Sweep::SWEEP, a, b, step, speed,
                               static_cast<uint32_t>(dwell), peak && zero);
        }
    } else if (!strcmp(c, "sweep.abort")) {
        _sweep.abort();
    } else if (!strcmp(c, "fault.clear")) {
        _safety.clear();
    } else {
        err = "unknown command";
    }
    reply(id, err);
}

void Protocol::sendHello() {
    JsonDocument doc;
    doc["t"] = "hello";
    doc["fw"] = cfg::FW_VERSION;
    doc["i_hard"] = cfg::LASER_I_HARD_LIMIT_mA;
    doc["i_max"] = Laser::maxCurrentFor(false);
    doc["i_max_cal"] = Laser::maxCurrentFor(true);
    doc["i_trip_cal"] = cfg::LASER_CAL_TRIP_mA;
    doc["i_ramp"] = cfg::LASER_RAMP_mA_PER_S;
    doc["t_min"] = cfg::TEMP_SET_MIN_C;
    doc["t_max"] = cfg::TEMP_SET_MAX_C;
    doc["tec_min"] = _tec.outputMin();
    doc["tec_max"] = _tec.outputMax();
    doc["ang_min"] = cfg::STAGE_MIN_DEG;
    doc["ang_max"] = cfg::STAGE_MAX_DEG;
    doc["ang_res"] = _stage.resolution();
    doc["stage_sim"] = Stage::SIMULATED;
    // Every address that answers on the I2C bus, for diagnosing an i2c fault
    // (expected: cfg::DAC_I2C_ADDR).
    // A stuck bus makes every probe wait for the I2C timeout, so stop after 100 ms and
    // say the scan did not finish rather than stall the control loop.
    JsonArray scan = doc["i2c_scan"].to<JsonArray>();
    uint32_t t0 = millis();
    bool complete = true;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (millis() - t0 > 100) {
            complete = false;
            break;
        }
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) scan.add(a);
    }
    doc["i2c_scan_complete"] = complete;
    JsonObject lines = doc["i2c_lines"].to<JsonObject>();
    lines["sda"] = i2cLines.sdaBefore;
    lines["scl"] = i2cLines.sclBefore;
    lines["clocks"] = i2cLines.clocks;
    lines["sda_after"] = i2cLines.sdaAfter;
    lines["scl_after"] = i2cLines.sclAfter;
    doc["dac_addr"] = cfg::DAC_I2C_ADDR;
    doc["dac_nv"] = _laser.dac().nvStateName();
    doc["adc_bypass"] = CFG_LASER_WITHOUT_ADC != 0;
    JsonObject sense = doc["sense"].to<JsonObject>();
    sense["r"] = cfg::LASER_SENSE_R_OHMS;
    sense["r_top"] = cfg::LASER_DIV_R_TOP_OHMS;
    sense["r_bot"] = cfg::LASER_DIV_R_BOT_OHMS;
    sense["rel_u"] = cfg::LASER_R_REL_UNCERTAINTY;
    sense["cal_off"] = cfg::LASER_ILD_OFFSET_mA;
    sense["cal_gain"] = cfg::LASER_ILD_GAIN;
    sense["u_gain"] = cfg::LASER_ILD_U_GAIN;
    sense["u_off"] = cfg::LASER_ILD_U_OFFSET_mA;
    sense["u_adc"] = cfg::LASER_ILD_U_ADC_mA;
    JsonArray cal = doc["cal"].to<JsonArray>();
    for (size_t i = 0; i < lasercal::TABLE_SIZE; i++) {
        JsonArray row = cal.add<JsonArray>();
        row.add(lasercal::TABLE[i].dacVolts);
        row.add(lasercal::TABLE[i].current_mA);
        row.add(lasercal::TABLE[i].power_mW);
    }
    JsonObject pid = doc["pid"].to<JsonObject>();
    pid["kp"] = _tec.pid().kp();
    pid["ki"] = _tec.pid().ki();
    pid["kd"] = _tec.pid().kd();
    emit(doc);
}

void Protocol::sendTelemetry() {
    // Stay quiet until a host is talking, so nothing blocks on an unread port.
    if (!_safety.hostAlive() || !Serial) return;
    JsonDocument doc;
    doc["t"] = "tlm";
    doc["ms"] = millis();
    doc["ls"] = _laser.stateName();
    doc["iset"] = r(_laser.current_mA(), 10);
    doc["itgt"] = r(_laser.target_mA(), 10);
    doc["cal_mode"] = _laser.calMode();
    // Measured laser current and its uncertainty (resistor tolerance only), mA; null
    // while there is no reading.
    float ild = _safety.laserCurrent_mA();
    if (isnan(ild)) {
        doc["ild"] = nullptr;
        doc["ild_u"] = nullptr;
    } else {
        doc["ild"] = r(ild, 100);
        doc["ild_u"] = r(_safety.laserCurrentUncertainty_mA(), 1000);
    }
    // The inputs of that calculation, V, at 10 uV so the GUI can show it worked through
    // (1 mV across 0.1 ohm is already 10 mA).
    doc["vsp"] = r(_safety.adc().voltage(cfg::ADC_CH_SENSE_P), 100000);
    doc["vsn"] = r(_safety.adc().voltage(cfg::ADC_CH_SENSE_N), 100000);
    doc["vin"] = r(_laser.dac().getVoltage(cfg::DAC_CH_LASER), 100000);
    doc["pmw"] = r(_laser.power_mW(), 10);
    // null while there is no valid thermistor reading, rather than a misleading 0.
    if (_tec.sensorFault() == TEC::SENSOR_OK) doc["temp"] = r(_tec.temperature(), 1000);
    else doc["temp"] = nullptr;
    doc["tset"] = r(_tec.setpoint(), 100);
    doc["tec"] = r(_tec.output(), 1000);
    doc["lock"] = _tec.locked();
    doc["shg_v"] = r(_tia.getVoltage(), 100000);
    doc["shg_uw"] = r(_tia.getOpticalPower_uW(), 10000);
    doc["ang"] = r(_stage.angle(), 10000);
    doc["moving"] = _stage.isMoving();
    doc["zeroed"] = _stage.zeroed();
    doc["sweep"] = _sweep.modeName();
    doc["adc_ok"] = _safety.adcOk();
    // Every analog pin, volts, to find what is wired where.
    JsonObject apins = doc["apins"].to<JsonObject>();
    static const char *const NAMES[ADC::NPINS] = {"A0", "A1", "A2", "A3", "A6", "A7"};
    for (uint8_t i = 0; i < ADC::NPINS; i++) apins[NAMES[i]] = r(_safety.adc().voltage(ADC::PINS[i]), 1000);
    doc["dac_ok"] = _laser.dacOk();
    JsonArray faults = doc["faults"].to<JsonArray>();
    for (uint8_t i = 0; i < Safety::NUM_FAULTS; i++) {
        if (_safety.faults() & (1 << i)) faults.add(Safety::faultName(i));
    }
    emit(doc, true);
}

#if CFG_FAST_CAPTURE
void Protocol::sendCapture(bool ok, const char *error, const char *event, float iBefore_mA, float iAfter_mA) {
    const fastcap::Result &res = fastcap::result;
    {
        JsonDocument doc;
        doc["t"] = "cap_start";
        doc["ok"] = ok;
        if (error) doc["error"] = error;
        doc["event"] = event;
        doc["iset_before"] = r(iBefore_mA, 100);
        doc["iset_after"] = r(iAfter_mA, 100);
        doc["n"] = ok ? res.n : 0;
        doc["trigger"] = res.trigger;
        doc["bin_us"] = r(res.binUs, 100);
        doc["ovf"] = res.overflows;
        doc["unit"] = "0.01 mV";
        emit(doc);
    }
    if (ok) {
        for (uint16_t i = 0; i < res.n; i += 50) {
            JsonDocument doc;
            doc["t"] = "cap";
            doc["i"] = i;
            JsonArray vp = doc["vp"].to<JsonArray>();
            JsonArray vn = doc["vn"].to<JsonArray>();
            for (uint16_t k = i; k < res.n && k < i + 50; k++) {
                vp.add(lroundf(res.vp_mV[k] * 100));
                vn.add(lroundf(res.vn_mV[k] * 100));
            }
            emit(doc);
            delay(2);  // let the USB FIFO drain between lines
        }
    }
    JsonDocument doc;
    doc["t"] = "cap_end";
    emit(doc);
}
#endif
