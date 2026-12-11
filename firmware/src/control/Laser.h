#ifndef LASER_H
#define LASER_H
#include <Arduino.h>
#include "../drivers/DAC.h"

// Laser diode current setpoint with a slew-limited ramp. The ramp runs here,
// in firmware, so the diode never sees a step no matter what the host sends.
class Laser {
public:
    enum State : uint8_t { OFF, RAMPING, ON, RAMP_DOWN, FAULT };

    explicit Laser(DAC &dac);
    bool begin();
    // Set-point limit: LASER_I_MAX_mA, or the table's end in calibration mode.
    float maxCurrent_mA() const;
    static float maxCurrentFor(bool calMode);
    // Measured current that trips over_current.
    float tripCurrent_mA() const;
    // Calibration mode (dummy load only). Turning it off ramps down to the normal limit.
    void setCalMode(bool on);
    bool calMode() const { return _calMode; }
    // Starts a ramp. nullptr on success, otherwise the reason.
    const char *setTarget(float current_mA);
    // Immediate, not ramped.
    void off();       // DAC to 0 at once (start-up, faults)
    void rampDown();  // ramp to 0 at LASER_RAMP_mA_PER_S (the laser.off command)
    // Off, and latched until clearFault().
    void fault();
    void clearFault();
    void update(float dt_s);

    State state() const { return _state; }
    const char *stateName() const;
    float current_mA() const { return _current_mA; }   // commanded now
    float target_mA() const { return _target_mA; }
    float power_mW() const;
    bool active() const { return _current_mA > 0.0f || _target_mA > 0.0f; }
    bool dacOk() const { return _dacOk; }
    const DAC &dac() const { return _dac; }
private:
    DAC &_dac;
    State _state;
    float _current_mA;
    float _target_mA;
    bool _dacOk;
    bool _calMode = false;
    void apply();
    void setEnable(bool on);
};
#endif
