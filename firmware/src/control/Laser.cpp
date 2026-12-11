#include "Laser.h"
#include "../config/BoardConfig.h"
#include "../lookup/LaserCalibration.h"

Laser::Laser(DAC &dac)
    : _dac(dac), _state(OFF), _current_mA(0.0f), _target_mA(0.0f), _dacOk(true) {}

bool Laser::begin() {
    if (cfg::PIN_LASER_ENABLE >= 0) {
        pinMode(cfg::PIN_LASER_ENABLE, OUTPUT);
        digitalWrite(cfg::PIN_LASER_ENABLE, LOW);
    }
    off();
    return _dacOk;
}

float Laser::maxCurrentFor(bool calMode) {
    if (calMode) return min(cfg::LASER_CAL_TRIP_mA, lasercal::maxCurrent_mA());
    return min(min(cfg::LASER_I_HARD_LIMIT_mA, cfg::LASER_I_MAX_mA), lasercal::maxCurrent_mA());
}

float Laser::maxCurrent_mA() const { return maxCurrentFor(_calMode); }

float Laser::tripCurrent_mA() const {
    return _calMode ? cfg::LASER_CAL_TRIP_mA : cfg::LASER_I_HARD_LIMIT_mA;
}

void Laser::setCalMode(bool on) {
    _calMode = on;
    if (_target_mA > maxCurrent_mA()) _target_mA = maxCurrent_mA();  // ramps down
}

const char *Laser::setTarget(float current_mA) {
    if (_state == FAULT) return "fault active";
    if (!(current_mA >= 0.0f)) return "current must be >= 0";  // also rejects NaN
    if (current_mA > maxCurrent_mA()) return "current above limit";
    _target_mA = current_mA;
    return nullptr;
}

void Laser::off() {
    _target_mA = 0.0f;
    _current_mA = 0.0f;
    if (_state != FAULT) _state = OFF;
    apply();
}

void Laser::rampDown() {
    // In FAULT the current is already 0; update() then does nothing.
    _target_mA = 0.0f;
}

void Laser::fault() {
    _state = FAULT;
    off();
}

void Laser::clearFault() {
    if (_state == FAULT) _state = OFF;
    // _dacOk is otherwise only refreshed when the output changes, so a DAC that failed
    // once (unpowered, unplugged) would keep the i2c fault latched until a reboot.
    // Set it up again and write 0 V; the result decides whether the fault comes back.
    if (_state == OFF) {
        _dac.begin();
        apply();
    }
}

void Laser::update(float dt_s) {
    if (_state == FAULT) return;
    float step = cfg::LASER_RAMP_mA_PER_S * dt_s;
    float diff = _target_mA - _current_mA;
    if (fabsf(diff) <= step) {
        if (_current_mA == _target_mA && _state != RAMPING && _state != RAMP_DOWN) return;
        _current_mA = _target_mA;
        _state = _current_mA > 0.0f ? ON : OFF;
    } else if (diff > 0.0f) {
        _current_mA += step;
        _state = RAMPING;
    } else {
        _current_mA -= step;
        _state = RAMP_DOWN;
    }
    apply();
}

void Laser::apply() {
    // Final clamp: nothing above the limit reaches the DAC. Leaving calibration mode
    // above the normal limit lets the ramp come down instead of jumping.
    float i = constrain(_current_mA, 0.0f, maxCurrentFor(true));
    if (!_calMode && _current_mA <= maxCurrent_mA()) i = min(i, maxCurrent_mA());
    float v = min(lasercal::currentToDacVolts(i), _dac.maxVoltage());
    _dacOk = _dac.setVoltage(cfg::DAC_CH_LASER, i > 0.0f ? v : 0.0f);
    setEnable(i > 0.0f);
}

void Laser::setEnable(bool on) {
    if (cfg::PIN_LASER_ENABLE >= 0) digitalWrite(cfg::PIN_LASER_ENABLE, on ? HIGH : LOW);
}

float Laser::power_mW() const { return lasercal::currentToPower_mW(_current_mA); }

const char *Laser::stateName() const {
    switch (_state) {
        case RAMPING: return "ramping";
        case ON: return "on";
        case RAMP_DOWN: return "ramp_down";
        case FAULT: return "fault";
        default: return "off";
    }
}
