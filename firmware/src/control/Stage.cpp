#include "Stage.h"
#include "../config/BoardConfig.h"

Stage::Stage()
    : _posSteps(0), _targetSteps(0), _zeroSteps(0),
      _stepIntervalUs(cfg::STAGE_MIN_STEP_INTERVAL_US), _lastStepUs(0),
      _dirPositive(true), _dirSet(false), _zeroed(false), _pulseHigh(false), _pulseStartUs(0) {}

bool Stage::begin() {
    pinMode(cfg::PIN_STAGE_STEP, OUTPUT);
    pinMode(cfg::PIN_STAGE_DIR, OUTPUT);
    pinMode(cfg::PIN_STAGE_ENABLE, OUTPUT);
    digitalWrite(cfg::PIN_STAGE_STEP, LOW);
    // A4988 table (MS1 MS2 MS3): full LLL, half HLL, quarter LHL, eighth HHL, sixteenth HHH.
    if (cfg::PIN_STAGE_MS1 >= 0 && cfg::PIN_STAGE_MS2 >= 0 && cfg::PIN_STAGE_MS3 >= 0) {
        const int m = cfg::STAGE_MICROSTEPS;
        pinMode(cfg::PIN_STAGE_MS1, OUTPUT);
        pinMode(cfg::PIN_STAGE_MS2, OUTPUT);
        pinMode(cfg::PIN_STAGE_MS3, OUTPUT);
        digitalWrite(cfg::PIN_STAGE_MS1, (m == 2 || m == 8 || m == 16) ? HIGH : LOW);
        digitalWrite(cfg::PIN_STAGE_MS2, (m == 4 || m == 8 || m == 16) ? HIGH : LOW);
        digitalWrite(cfg::PIN_STAGE_MS3, (m == 16) ? HIGH : LOW);
    }
    // Driver stays enabled so the motor holds the crystal angle between moves.
    digitalWrite(cfg::PIN_STAGE_ENABLE, LOW);
    _posSteps = 0;
    _targetSteps = 0;
    _zeroSteps = 0;
    setSpeed(cfg::STAGE_JOG_SPEED_DEG_S);
    return true;
}

float Stage::resolution() const {
    return 360.0f / (cfg::STAGE_STEPS_PER_REV * cfg::STAGE_MICROSTEPS * cfg::STAGE_GEAR_RATIO);
}

float Stage::angle() const { return (_posSteps - _zeroSteps) * resolution(); }

long Stage::stepsFor(float angle_deg) const { return _zeroSteps + lroundf(angle_deg / resolution()); }

bool Stage::stepsInTravel(long steps) const {
    // Half a step of slack so a limit that falls between two steps is still reachable.
    float mech = steps * resolution();
    float slack = 0.5f * resolution();
    return mech >= cfg::STAGE_MIN_DEG - slack && mech <= cfg::STAGE_MAX_DEG + slack;
}

bool Stage::inTravel(float angle_deg) const {
    return !isnan(angle_deg) && stepsInTravel(stepsFor(angle_deg));
}

void Stage::setSpeed(float speed_deg_s) {
    float interval = 1.0e6f * resolution() / speed_deg_s;
    if (interval < cfg::STAGE_MIN_STEP_INTERVAL_US) interval = cfg::STAGE_MIN_STEP_INTERVAL_US;
    if (interval > 60.0e6f) interval = 60.0e6f;
    _stepIntervalUs = static_cast<uint32_t>(interval);
}

void Stage::update() {
    uint32_t now = micros();
    // End a pulse once it has been high long enough, without blocking the loop.
    if (_pulseHigh) {
        if (static_cast<uint32_t>(now - _pulseStartUs) >= cfg::STAGE_STEP_PULSE_US) {
            digitalWrite(cfg::PIN_STAGE_STEP, LOW);
            _pulseHigh = false;
        }
        return;
    }
    if (_posSteps == _targetSteps) return;
    if (static_cast<uint32_t>(now - _lastStepUs) < _stepIntervalUs) return;

    bool positive = _targetSteps > _posSteps;
    if (!_dirSet || positive != _dirPositive) {
        bool high = (cfg::STAGE_DIR_POSITIVE_LEVEL == HIGH) == positive;
        digitalWrite(cfg::PIN_STAGE_DIR, high ? HIGH : LOW);
        _dirPositive = positive;
        _dirSet = true;
        delayMicroseconds(10);  // direction setup time
    }
    digitalWrite(cfg::PIN_STAGE_STEP, HIGH);  // the A4988 steps on this rising edge
    _pulseHigh = true;
    _pulseStartUs = micros();
    _posSteps += positive ? 1 : -1;
    _lastStepUs = _pulseStartUs;
}

const char *Stage::moveTo(float angle_deg, float speed_deg_s) {
    if (isnan(angle_deg)) return "bad angle";
    if (!(speed_deg_s > 0.0f)) return "speed must be positive";
    long steps = stepsFor(angle_deg);
    if (!stepsInTravel(steps)) return "target outside stage travel";
    setSpeed(speed_deg_s);
    _targetSteps = steps;
    return nullptr;
}

const char *Stage::jog(float delta_deg) {
    if (isnan(delta_deg)) return "bad angle";
    long delta = lroundf(delta_deg / resolution());
    if (delta == 0) return "move is smaller than one motor step";
    long steps = _targetSteps + delta;
    if (!stepsInTravel(steps)) return "target outside stage travel";
    setSpeed(cfg::STAGE_JOG_SPEED_DEG_S);
    _targetSteps = steps;
    return nullptr;
}

const char *Stage::setZeroHere() {
    if (isMoving()) return "stage is moving";
    _zeroSteps = _posSteps;
    _zeroed = true;
    return nullptr;
}

void Stage::home() {
    _zeroSteps = 0;
    _zeroed = false;
    setSpeed(cfg::STAGE_JOG_SPEED_DEG_S);
    _targetSteps = 0;
}

void Stage::stop() { _targetSteps = _posSteps; }
