#ifndef ADC_H
#define ADC_H
#include <Arduino.h>

// The Nano ESP32's own ADC (ESP32-S3, 12 bit, 0 to about 3.1 V at 12 dB attenuation,
// factory-calibrated through analogReadMilliVolts). Every ADC_PERIOD_MS, each analog
// pin not used by I2C (A0-A3, A6, A7) is averaged over ADC_SAMPLES samples spread
// across ADC_WINDOW_US; update() takes one sample of each pin per call when due, so it
// never blocks for the whole window. Channels are the pin numbers.
class ADC {
public:
    static const uint8_t NPINS = 6;
    static const uint8_t PINS[NPINS];

    ADC();
    bool begin();
    // After the pins were taken away (FastCapture): set them up again, start a new window.
    void restart() { begin(); _sampling = false; }
    void update();
    // Volts at the pin; NAN until the first reading or for a pin not sampled.
    float voltage(uint8_t pin) const;
    uint32_t sampleCount(uint8_t pin) const;
    bool ok() const { return _count > 0; }
private:
    float _volts[NPINS];
    uint32_t _sum[NPINS];  // mV, over the window in progress
    uint32_t _count;
    uint32_t _lastMs;
    uint32_t _windowStartUs;
    uint8_t _slot;         // samples taken in this window
    bool _sampling;
};
#endif
