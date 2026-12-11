#ifndef SAFETY_H
#define SAFETY_H
#include <Arduino.h>
#include "../drivers/ADC.h"
#include "Laser.h"
#include "Sweep.h"
#include "TEC.h"

// Watches for unsafe conditions and shuts the laser down. Faults latch: the
// laser stays off until the host sends fault.clear and the cause is gone.
class Safety {
public:
    enum Fault : uint8_t {
        THERM_OPEN = 1 << 0,
        THERM_SHORT = 1 << 1,
        OVER_TEMP = 1 << 2,
        UNDER_TEMP = 1 << 3,
        I2C = 1 << 4,
        HOST_LOST = 1 << 5,
        OVER_CURRENT = 1 << 6,
    };
    static const uint8_t NUM_FAULTS = 7;

    Safety(ADC &adc, Laser &laser, TEC &tec, Sweep &sweep);
    void check();
    void hostSeen() { _lastHostMs = millis(); _hostEver = true; }
    bool hostAlive() const;
    void clear();
    uint8_t faults() const { return _faults; }
    static const char *faultName(uint8_t bitIndex);
    // Laser current from the sense resistor (A0/A1), corrected with the calibration in
    // BoardConfig.h (LASER_ILD_*), and its standard uncertainty. NAN while there is no reading.
    float laserCurrent_mA() const;
    float laserCurrentUncertainty_mA() const;
    bool adcOk() const { return _adc.ok(); }
    const ADC &adc() const { return _adc; }
private:
    ADC &_adc;
    Laser &_laser;
    TEC &_tec;
    Sweep &_sweep;
    uint8_t _faults;
    uint32_t _lastHostMs;
    bool _hostEver;
    void raise(uint8_t fault, bool immediate);
};
#endif
