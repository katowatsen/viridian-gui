#ifndef STAGE_H
#define STAGE_H
#include <Arduino.h>

// Stepper motor through an A4988 driver, run open loop: the reported angle is the
// commanded step count, so a stalled or hand-turned motor goes unnoticed.
// Angles are relative to the user zero; travel limits are relative to the
// power-up position.
class Stage {
public:
    static constexpr bool SIMULATED = false;

    Stage();
    bool begin();
    // Call on every pass of loop(); issues at most one step.
    void update();

    // nullptr on success, otherwise the reason. Targets are rounded to the nearest
    // step, so read angle() afterwards for where the stage really is.
    const char *moveTo(float angle_deg, float speed_deg_s);
    const char *jog(float delta_deg);
    const char *setZeroHere();
    // Returns to the power-up position and forgets the user zero.
    void home();
    void stop();

    float angle() const;
    bool isMoving() const { return _posSteps != _targetSteps; }
    bool zeroed() const { return _zeroed; }
    bool inTravel(float angle_deg) const;
    // Degrees per step.
    float resolution() const;
private:
    long _posSteps;     // steps from the power-up position
    long _targetSteps;
    long _zeroSteps;    // step count of the user zero
    uint32_t _stepIntervalUs;
    uint32_t _lastStepUs;
    bool _dirPositive;
    bool _dirSet;
    bool _zeroed;
    bool _pulseHigh;    // STEP is high; it is set low again on a later update()
    uint32_t _pulseStartUs;
    long stepsFor(float angle_deg) const;
    bool stepsInTravel(long steps) const;
    void setSpeed(float speed_deg_s);
};
#endif
