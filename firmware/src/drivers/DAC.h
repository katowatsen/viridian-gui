#ifndef DAC_H
#define DAC_H
#include <Arduino.h>
#include <Wire.h>

// MCP47FEB22: dual 12-bit I2C DAC. At power-up the outputs load what the EEPROM
// holds, which from the factory is MID-SCALE (7FFh, VDD/2), not 0 V. begin() zeroes
// the outputs, then programs the EEPROM to 0 V if it is not already, so a new chip
// stops starting at mid-scale from its second power-up on.
class DAC {
public:
    // Result of the EEPROM power-up check in begin().
    enum NvState : uint8_t { NV_UNKNOWN, NV_OK, NV_PROGRAMMED, NV_LOCKED, NV_FAILED };

    DAC();
    bool begin(TwoWire &wire = Wire);
    NvState nvState() const { return _nv; }
    const char *nvStateName() const;
    // False if out of range, or if the device did not acknowledge and read back the value.
    bool setVoltage(uint8_t channel, float voltage);
    float getVoltage(uint8_t channel) const;
    float maxVoltage() const;
    bool ok() const { return _ok; }
private:
    TwoWire *_wire;
    uint8_t _address;
    float _channelVoltage[2];
    bool _ok;
    NvState _nv;
    NvState programPowerOn();
    bool waitEepromIdle();
    uint16_t voltageToCode(float voltage) const;
    bool writeRegister(uint8_t reg, uint16_t value);
    bool readRegister(uint8_t reg, uint16_t &value);
};
#endif
