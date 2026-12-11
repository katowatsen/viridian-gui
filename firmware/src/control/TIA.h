#ifndef TIA_H
#define TIA_H
#include <Arduino.h>
#include "../drivers/ADC.h"

class TIA {
public:
    explicit TIA(ADC &adc);
    // Volts at the amplifier output, after the board divider, sign and offset.
    float getVoltage() const;
    float getPhotocurrent() const;      // A
    float getOpticalPower_uW() const;
    uint32_t sampleCount() const;
    bool adcOk() const;
private:
    ADC &_adc;
};
#endif
