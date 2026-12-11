#ifndef TEC_H
#define TEC_H
#include <Arduino.h>
#include "../drivers/ADC.h"
#include "Pid.h"
#include "TecOutput.h"

class TEC {
public:
    enum SensorFault : uint8_t { SENSOR_OK, SENSOR_OPEN, SENSOR_SHORT, SENSOR_NO_DATA };

    TEC(ADC &adc, TecOutput &output);
    bool begin();
    void update();
    // nullptr on success, otherwise the reason.
    const char *setTemperature(float temperature_C);
    void setGains(float kp, float ki, float kd);  // also saved to flash
    void disableOutput();
    // While set, the temperature is still measured but the Peltier is not driven.
    void setInhibit(bool on);
    // EXPERIMENT (CFG_FAST_CAPTURE): host-commanded off (tec.off / tec.on), separate from
    // the safety inhibit. Output IN1 = IN2 = 0 at once; the thermistor is still read.
    void setHostOff(bool on) {
        if (on && !_hostOff) disableOutput();
        _hostOff = on;
    }
    bool hostOff() const { return _hostOff; }

    float temperature() const { return _temperature; }
    float setpoint() const { return _setpoint; }
    float output() const { return _output; }  // -1 cool .. +1 heat
    // Range the output can actually take (the H-bridge duty caps).
    float outputMin() const { return _out.minCommand(); }
    float outputMax() const { return _out.maxCommand(); }
    bool locked() const;
    SensorFault sensorFault() const { return _sensorFault; }
    const Pid &pid() const { return _pid; }
private:
    ADC &_adc;
    TecOutput &_out;
    Pid _pid;
    float _setpoint;
    float _temperature;
    float _output;
    uint32_t _lastSample;
    uint32_t _lastStepMs;
    SensorFault _sensorFault;
    bool _inhibit;
    bool _hostOff = false;
    static float resistanceToTemperature(float resistance);
};
#endif
