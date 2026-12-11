#include "TIA.h"
#include "../config/BoardConfig.h"

TIA::TIA(ADC &adc) : _adc(adc) {}

float TIA::getVoltage() const {
    // Not the last good sample once the ADC has stopped answering: report no signal.
    if (!_adc.ok()) return 0.0f;
    float v = _adc.voltage(cfg::ADC_CH_TIA);
    if (isnan(v)) return 0.0f;
    return cfg::TIA_SIGN * v * cfg::ADC_SCALE_TIA - cfg::TIA_OFFSET_V;
}

float TIA::getPhotocurrent() const { return getVoltage() / cfg::TIA_FEEDBACK_OHMS; }

float TIA::getOpticalPower_uW() const {
    return getPhotocurrent() / cfg::TIA_RESPONSIVITY_A_PER_W * 1.0e6f;
}

bool TIA::adcOk() const { return _adc.ok(); }

uint32_t TIA::sampleCount() const { return _adc.sampleCount(cfg::ADC_CH_TIA); }
