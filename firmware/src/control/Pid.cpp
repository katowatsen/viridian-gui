#include "Pid.h"

Pid::Pid(float kp, float ki, float kd, float outMin, float outMax, float dFilterHz)
    : _kp(kp), _ki(ki), _kd(kd), _outMin(outMin), _outMax(outMax), _dFilterHz(dFilterHz),
      _integral(0.0f), _lastMeasured(0.0f), _dFiltered(0.0f), _first(true) {}

void Pid::setGains(float kp, float ki, float kd) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
    reset();
}

void Pid::setOutputLimits(float outMin, float outMax) {
    _outMin = outMin;
    _outMax = outMax;
    _integral = constrain(_integral, _outMin, _outMax);
}

void Pid::reset() {
    _integral = 0.0f;
    _dFiltered = 0.0f;
    _first = true;
}

float Pid::update(float setpoint, float measured, float dt_s) {
    if (dt_s <= 0.0f) dt_s = 1e-3f;
    float error = setpoint - measured;

    float dRaw = _first ? 0.0f : (measured - _lastMeasured) / dt_s;
    _lastMeasured = measured;
    _first = false;
    float alpha = dt_s / (dt_s + 1.0f / (2.0f * PI * _dFilterHz));
    _dFiltered += alpha * (dRaw - _dFiltered);

    float unsat = _kp * error + _integral - _kd * _dFiltered;
    float out = constrain(unsat, _outMin, _outMax);

    // Anti-windup: integrate only when not saturated, or when the error would
    // bring the output back from the limit.
    bool saturatedHigh = unsat > _outMax;
    bool saturatedLow = unsat < _outMin;
    if ((!saturatedHigh && !saturatedLow) || (saturatedHigh && error < 0.0f) || (saturatedLow && error > 0.0f)) {
        _integral += _ki * error * dt_s;
        _integral = constrain(_integral, _outMin, _outMax);
    }
    return out;
}
