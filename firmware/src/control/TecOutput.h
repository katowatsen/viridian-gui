#ifndef TEC_OUTPUT_H
#define TEC_OUTPUT_H
#include <Arduino.h>

// The temperature loop's output, as a signed command:
//   -1 = full cooling, 0 = off, +1 = full heating.
class TecOutput {
public:
    virtual ~TecOutput() {}
    virtual bool begin() = 0;
    virtual void set(float command) = 0;
    // Off at once, no ramp (faults, sensor loss).
    virtual void off() { set(0.0f); }
    virtual float minCommand() const = 0;
    virtual float maxCommand() const = 0;
};

// DRV8871 H-bridge with both inputs driven by PWM, drive/brake: the sign of the
// command picks the direction, so the Peltier can heat and cool. set() applies a
// deadband, slew-limits the duty, and on a change of direction ramps to 0 and waits
// TEC_REVERSE_DWELL_MS before driving the other way.
class HBridgeTecOutput : public TecOutput {
public:
    bool begin() override;
    void set(float command) override;
    void off() override;
    float minCommand() const override;
    float maxCommand() const override;
    float applied() const { return _applied; }  // signed duty now on the bridge
private:
    float _applied = 0.0f;
    int8_t _lastDir = 0;        // direction of the last nonzero drive
    uint32_t _zeroSinceMs = 0;  // when _applied last reached 0
    uint32_t _lastMs = 0;
    void write(float duty);
};
#endif
