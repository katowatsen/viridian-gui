#include "DAC.h"
#include "../config/BoardConfig.h"

// Register addresses (MCP47FEBXX datasheet DS20005375, memory map).
static const uint8_t REG_DAC0 = 0x00;
static const uint8_t REG_VREF = 0x08;
static const uint8_t REG_POWERDOWN = 0x09;
static const uint8_t REG_GAIN_STATUS = 0x0A;
static const uint8_t REG_WIPERLOCK = 0x0B;
static const uint8_t REG_NV_DAC0 = 0x10;
static const uint8_t REG_NV_VREF = 0x18;
static const uint8_t REG_NV_POWERDOWN = 0x19;
static const uint16_t STATUS_EEWA = 0x0040;  // EEPROM write cycle in progress
static const uint32_t EEPROM_WRITE_TIMEOUT_MS = 50;  // tWC is 16 ms max
// Command byte = (register << 3) | command bits.
static const uint8_t CMD_WRITE = 0x00;
static const uint8_t CMD_READ = 0x06;
static const uint16_t FULL_SCALE = 4095;

DAC::DAC() : _wire(&Wire), _address(cfg::DAC_I2C_ADDR), _ok(false), _nv(NV_UNKNOWN) {
    _channelVoltage[0] = 0.0f;
    _channelVoltage[1] = 0.0f;
}

bool DAC::begin(TwoWire &wire) {
    _wire = &wire;
    // Reference = VDD, gain x1, both outputs powered and at 0 V.
    _ok = writeRegister(REG_VREF, 0x0000) &&
          writeRegister(REG_GAIN_STATUS, 0x0000) &&
          writeRegister(REG_POWERDOWN, 0x0000) &&
          writeRegister(REG_DAC0, 0) &&
          writeRegister(REG_DAC0 + 1, 0);
    if (_ok && _nv != NV_OK && _nv != NV_PROGRAMMED) _nv = programPowerOn();
    return _ok;
}

// Makes the EEPROM power-up values 0 V on both outputs, VREF = VDD, not powered down.
// Writes only registers that differ, so a programmed chip sees no EEPROM writes.
// Needs no high voltage on HVC unless WiperLock has been turned on.
DAC::NvState DAC::programPowerOn() {
    const uint8_t regs[] = {REG_NV_DAC0, REG_NV_DAC0 + 1, REG_NV_VREF, REG_NV_POWERDOWN};
    const uint16_t masks[] = {0x0FFF, 0x0FFF, 0x000F, 0x000F};
    bool wrote = false;
    for (size_t i = 0; i < sizeof(regs); i++) {
        uint16_t v;
        if (!readRegister(regs[i], v)) return NV_FAILED;
        if ((v & masks[i]) == 0) continue;
        if (!writeRegister(regs[i], 0) || !waitEepromIdle()) {
            uint16_t lock = 0;
            return readRegister(REG_WIPERLOCK, lock) && lock != 0 ? NV_LOCKED : NV_FAILED;
        }
        if (!readRegister(regs[i], v) || (v & masks[i]) != 0) return NV_FAILED;
        wrote = true;
    }
    return wrote ? NV_PROGRAMMED : NV_OK;
}

bool DAC::waitEepromIdle() {
    uint32_t t0 = millis();
    while (millis() - t0 < EEPROM_WRITE_TIMEOUT_MS) {
        uint16_t status;
        if (readRegister(REG_GAIN_STATUS, status) && !(status & STATUS_EEWA)) return true;
        delay(1);
    }
    return false;
}

const char *DAC::nvStateName() const {
    switch (_nv) {
        case NV_OK: return "ok";
        case NV_PROGRAMMED: return "programmed";
        case NV_LOCKED: return "locked";
        case NV_FAILED: return "failed";
        default: return "unknown";
    }
}

bool DAC::setVoltage(uint8_t channel, float voltage) {
    if (channel > 1) return false;
    if (!(voltage >= 0.0f) || voltage > maxVoltage()) return false;  // also rejects NaN
    uint16_t code = voltageToCode(voltage);
    uint16_t back = 0xFFFF;
    _ok = writeRegister(REG_DAC0 + channel, code) &&
          readRegister(REG_DAC0 + channel, back) &&
          (back & 0x0FFF) == code;
    if (_ok) _channelVoltage[channel] = voltage;
    return _ok;
}

float DAC::getVoltage(uint8_t channel) const {
    if (channel > 1) return 0.0f;
    return _channelVoltage[channel];
}

float DAC::maxVoltage() const {
    return cfg::DAC_VREF * FULL_SCALE / 4096.0f;
}

uint16_t DAC::voltageToCode(float voltage) const {
    long code = lroundf(voltage / cfg::DAC_VREF * 4096.0f);
    if (code < 0) code = 0;
    if (code > FULL_SCALE) code = FULL_SCALE;
    return static_cast<uint16_t>(code);
}

bool DAC::writeRegister(uint8_t reg, uint16_t value) {
    _wire->beginTransmission(_address);
    _wire->write(static_cast<uint8_t>((reg << 3) | CMD_WRITE));
    _wire->write(static_cast<uint8_t>(value >> 8));
    _wire->write(static_cast<uint8_t>(value & 0xFF));
    return _wire->endTransmission() == 0;
}

bool DAC::readRegister(uint8_t reg, uint16_t &value) {
    _wire->beginTransmission(_address);
    _wire->write(static_cast<uint8_t>((reg << 3) | CMD_READ));
    if (_wire->endTransmission(false) != 0) return false;
    if (_wire->requestFrom(_address, static_cast<uint8_t>(2)) != 2) return false;
    uint8_t hi = _wire->read();
    uint8_t lo = _wire->read();
    value = (static_cast<uint16_t>(hi) << 8) | lo;
    return true;
}
