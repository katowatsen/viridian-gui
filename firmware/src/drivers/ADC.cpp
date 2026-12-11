#include "ADC.h"
#include "../config/BoardConfig.h"

// A4/A5 are SDA/SCL for the DAC: reading them as analog would take them off the bus.
const uint8_t ADC::PINS[ADC::NPINS] = {A0, A1, A2, A3, A6, A7};

ADC::ADC() : _count(0), _lastMs(0), _windowStartUs(0), _slot(0), _sampling(false) {
    for (uint8_t i = 0; i < NPINS; i++) {
        _volts[i] = NAN;
        _sum[i] = 0;
    }
}

bool ADC::begin() {
    analogReadResolution(12);
    for (uint8_t i = 0; i < NPINS; i++) analogSetPinAttenuation(PINS[i], ADC_11db);
    return true;
}

void ADC::update() {
    if (!_sampling) {
        uint32_t now = millis();
        if (_count > 0 && now - _lastMs < cfg::ADC_PERIOD_MS) return;
        _lastMs = now;
        _windowStartUs = micros();
        _slot = 0;
        for (uint8_t i = 0; i < NPINS; i++) _sum[i] = 0;
        _sampling = true;
    }
    uint32_t due = _windowStartUs + static_cast<uint32_t>(
        static_cast<uint64_t>(_slot) * cfg::ADC_WINDOW_US / cfg::ADC_SAMPLES);
    if (static_cast<int32_t>(micros() - due) < 0) return;
    for (uint8_t i = 0; i < NPINS; i++) _sum[i] += analogReadMilliVolts(PINS[i]);
    if (++_slot < cfg::ADC_SAMPLES) return;
    for (uint8_t i = 0; i < NPINS; i++) _volts[i] = _sum[i] / (1000.0f * cfg::ADC_SAMPLES);
    _count++;
    _sampling = false;
}

float ADC::voltage(uint8_t pin) const {
    for (uint8_t i = 0; i < NPINS; i++)
        if (PINS[i] == pin) return _volts[i];
    return NAN;
}

uint32_t ADC::sampleCount(uint8_t pin) const {
    for (uint8_t i = 0; i < NPINS; i++)
        if (PINS[i] == pin) return _count;
    return 0;
}
