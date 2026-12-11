#include "TEC.h"
#include <Preferences.h>
#include "../config/BoardConfig.h"

static const char NVS_NS[] = "tec";

TEC::TEC(ADC &adc, TecOutput &output)
    : _adc(adc), _out(output),
      _pid(cfg::PID_KP, cfg::PID_KI, cfg::PID_KD, -1.0f, 1.0f, cfg::PID_D_FILTER_HZ),
      _setpoint(cfg::TEMP_SET_DEFAULT_C), _temperature(NAN), _output(0.0f),
      _lastSample(0), _lastStepMs(0), _sensorFault(SENSOR_NO_DATA), _inhibit(false) {}

bool TEC::begin() {
    bool ok = _out.begin();
    _pid.setOutputLimits(_out.minCommand(), _out.maxCommand());
    Preferences prefs;
    if (prefs.begin(NVS_NS, true)) {
        float kp = prefs.getFloat("kp", cfg::PID_KP);
        float ki = prefs.getFloat("ki", cfg::PID_KI);
        float kd = prefs.getFloat("kd", cfg::PID_KD);
        prefs.end();
        if (kp >= 0.0f && ki >= 0.0f && kd >= 0.0f) _pid.setGains(kp, ki, kd);
    }
    return ok;
}

void TEC::update() {
    // If the ADC stops answering, no new samples arrive and the last reading would
    // otherwise be kept, with the Peltier still driven at the last output.
    if (!_adc.ok()) {
        if (_sensorFault != SENSOR_NO_DATA) {
            _sensorFault = SENSOR_NO_DATA;
            _temperature = NAN;
            disableOutput();
        }
        return;
    }
    uint32_t n = _adc.sampleCount(cfg::ADC_CH_THERM);
    if (n == _lastSample) return;
    _lastSample = n;
    uint32_t now = millis();
    float dt = _lastStepMs == 0 ? 0.2f : (now - _lastStepMs) / 1000.0f;
    _lastStepMs = now;

    float v = _adc.voltage(cfg::ADC_CH_THERM) * cfg::ADC_SCALE_THERM;
    // Thermistor on the low side: V = Vref * Rt / (Rt + Rfixed).
    if (isnan(v)) {
        _sensorFault = SENSOR_NO_DATA;
    } else if (v < 0.02f * cfg::THERM_VREF) {
        _sensorFault = SENSOR_SHORT;
    } else if (v > 0.98f * cfg::THERM_VREF || v > 0.98f * cfg::ADC_FULL_SCALE_V * cfg::ADC_SCALE_THERM) {
        // At the reference, or pinned at the ADC's full scale.
        _sensorFault = SENSOR_OPEN;
    } else {
        _sensorFault = SENSOR_OK;
    }
    if (_sensorFault != SENSOR_OK) {
        _temperature = NAN;  // never report a stale reading
        disableOutput();
        return;
    }
    float resistance = cfg::THERM_R_FIXED * v / (cfg::THERM_VREF - v);
    _temperature = resistanceToTemperature(resistance);
    if (_inhibit || _hostOff) return;
    _output = _pid.update(_setpoint, _temperature, dt);
    _out.set(_output);
}

const char *TEC::setTemperature(float temperature_C) {
    if (!(temperature_C >= cfg::TEMP_SET_MIN_C && temperature_C <= cfg::TEMP_SET_MAX_C))
        return "setpoint out of range";
    _setpoint = temperature_C;
    return nullptr;
}

void TEC::setGains(float kp, float ki, float kd) {
    _pid.setGains(kp, ki, kd);
    Preferences prefs;
    if (prefs.begin(NVS_NS, false)) {
        prefs.putFloat("kp", kp);
        prefs.putFloat("ki", ki);
        prefs.putFloat("kd", kd);
        prefs.end();
    }
}

void TEC::setInhibit(bool on) {
    if (on && !_inhibit) disableOutput();
    _inhibit = on;
}

void TEC::disableOutput() {
    _output = 0.0f;
    _out.off();
    _pid.reset();
}

bool TEC::locked() const {
    return _sensorFault == SENSOR_OK && fabsf(_temperature - _setpoint) < cfg::TEMP_LOCK_WINDOW_C;
}

float TEC::resistanceToTemperature(float resistance) {
    // Steinhart-Hart, coefficients fitted to the thermistor's datasheet table.
    float lnR = logf(resistance);
    float invT = cfg::THERM_SH_A + cfg::THERM_SH_B * lnR + cfg::THERM_SH_C * lnR * lnR * lnR;
    return 1.0f / invT - 273.15f;
}
