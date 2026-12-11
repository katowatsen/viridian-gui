#include "Safety.h"
#include "../config/BoardConfig.h"

#if CFG_LASER_WITHOUT_ADC
#warning "CFG_LASER_WITHOUT_ADC=1: laser allowed without the ADC - no over-current or over-temperature protection. TODO(adc)"
#endif

static const uint32_t STARTUP_GRACE_MS = 2000;  // time for the first ADC readings

Safety::Safety(ADC &adc, Laser &laser, TEC &tec, Sweep &sweep)
    : _adc(adc), _laser(laser), _tec(tec), _sweep(sweep), _faults(0), _lastHostMs(0), _hostEver(false) {}

bool Safety::hostAlive() const {
    return _hostEver && (millis() - _lastHostMs) < cfg::HOST_TIMEOUT_MS;
}

namespace {
// The two terms of the laser current, in A.
struct SenseTerms {
    float divider;  // (Vin - Vs-) / (R_TOP + R_BOT)
    float sense;    // (Vs+ - Vs-) / R_SENSE
};
}

static bool senseTerms(const ADC &adc, const Laser &laser, SenseTerms &t) {
    if (!adc.ok()) return false;
    float vp = adc.voltage(cfg::ADC_CH_SENSE_P);
    float vn = adc.voltage(cfg::ADC_CH_SENSE_N);
    if (isnan(vp) || isnan(vn)) return false;
    float vin = laser.dac().getVoltage(cfg::DAC_CH_LASER);
    t.divider = (vin - vn) / (cfg::LASER_DIV_R_TOP_OHMS + cfg::LASER_DIV_R_BOT_OHMS);
    t.sense = (vp - vn) / cfg::LASER_SENSE_R_OHMS;
    return true;
}

float Safety::laserCurrent_mA() const {
    SenseTerms t;
    if (!senseTerms(_adc, _laser, t)) return NAN;
    float raw = (t.divider + t.sense) * 1000.0f;
    return (raw - cfg::LASER_ILD_OFFSET_mA) / cfg::LASER_ILD_GAIN;
}

float Safety::laserCurrentUncertainty_mA() const {
    // From the calibration (BoardConfig.h): gain and offset of the fit, and the ADC's
    // non-repeating scatter about it, in quadrature.
    float i = laserCurrent_mA();
    if (isnan(i)) return NAN;
    float uGain = fabsf(i) * cfg::LASER_ILD_U_GAIN;
    return sqrtf(uGain * uGain + cfg::LASER_ILD_U_OFFSET_mA * cfg::LASER_ILD_U_OFFSET_mA +
                 cfg::LASER_ILD_U_ADC_mA * cfg::LASER_ILD_U_ADC_mA);
}

void Safety::raise(uint8_t fault, bool immediate) {
    bool isNew = (_faults & fault) == 0;
    _faults |= fault;
    if (immediate) {
        _laser.fault();
    } else if (isNew) {
        _laser.setTarget(0.0f);
    }
    if (isNew) _sweep.abort();
}

void Safety::check() {
    if (millis() < STARTUP_GRACE_MS) return;

    // With the bypass on, a silent ADC is tolerated; see CFG_LASER_WITHOUT_ADC.
    const bool adcBypassed = CFG_LASER_WITHOUT_ADC && !_adc.ok();
    if ((!_adc.ok() && !adcBypassed) || !_laser.dacOk()) raise(I2C, true);

    switch (_tec.sensorFault()) {
        case TEC::SENSOR_OPEN: raise(THERM_OPEN, true); break;
        case TEC::SENSOR_SHORT: raise(THERM_SHORT, true); break;
        case TEC::SENSOR_NO_DATA:
            if (!adcBypassed) raise(I2C, true);
            break;
        case TEC::SENSOR_OK:
            if (_tec.temperature() > cfg::TEMP_FAULT_HIGH_C) raise(OVER_TEMP, true);
            if (_tec.temperature() < cfg::TEMP_FAULT_LOW_C) raise(UNDER_TEMP, true);
            break;
    }

    // Keep the TEC off while any temperature fault is latched, not just while the
    // reading is bad: a thermistor that comes back after an open must not restart the
    // loop until fault.clear. With heating available, a reversed Peltier (or
    // TEC_HEAT_IS_IN1 set wrong) also runs away until over_temp / under_temp trip.
    _tec.setInhibit(_faults & (THERM_OPEN | THERM_SHORT | OVER_TEMP | UNDER_TEMP));

    // Over-current: one measured reading (64-sample average over 10 ms, every 100 ms)
    // above the trip current (hard limit, or LASER_CAL_TRIP_mA in calibration mode)
    // while the laser is driven. Only while driven: with no current
    // the sense node floats and reads noise. A missing reading is the I2C fault above.
    if (_laser.active()) {
        float ild = laserCurrent_mA();
        if (!isnan(ild) && ild > _laser.tripCurrent_mA()) raise(OVER_CURRENT, true);
    }

    if (_laser.active() && !hostAlive()) raise(HOST_LOST, false);
}

void Safety::clear() {
    // Conditions that still hold are raised again on the next check().
    _faults = 0;
    _laser.clearFault();
}

const char *Safety::faultName(uint8_t bitIndex) {
    static const char *const NAMES[NUM_FAULTS] = {
        "therm_open", "therm_short", "over_temp", "under_temp", "i2c", "host_lost", "over_current",
    };
    return bitIndex < NUM_FAULTS ? NAMES[bitIndex] : "unknown";
}
