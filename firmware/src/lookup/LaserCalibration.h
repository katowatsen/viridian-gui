#ifndef LASER_CALIBRATION_H
#define LASER_CALIBRATION_H
#include <Arduino.h>

struct LaserCalPoint {
    float dacVolts;
    float current_mA;
    float power_mW;
};

namespace lasercal {
extern const LaserCalPoint TABLE[];
extern const size_t TABLE_SIZE;

float maxCurrent_mA();
// Linear interpolation between rows, clamped to the table ends.
float currentToDacVolts(float current_mA);
float currentToPower_mW(float current_mA);
// DAC volts -> table current (inverse of currentToDacVolts), for setting the DAC voltage
// directly while recalibrating: the ramp then ends exactly at that voltage.
float dacVoltsToCurrent(float dacVolts);
float maxDacVolts();
}
#endif
