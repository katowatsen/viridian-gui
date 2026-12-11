#ifndef PID_H
#define PID_H
#include <Arduino.h>

class Pid {
public:
    Pid(float kp, float ki, float kd, float outMin, float outMax, float dFilterHz);
    void setGains(float kp, float ki, float kd);
    void setOutputLimits(float outMin, float outMax);
    void reset();
    float update(float setpoint, float measured, float dt_s);
    float kp() const { return _kp; }
    float ki() const { return _ki; }
    float kd() const { return _kd; }
private:
    float _kp, _ki, _kd;
    float _outMin, _outMax;
    float _dFilterHz;
    float _integral;
    float _lastMeasured;
    float _dFiltered;
    bool _first;
};
#endif
