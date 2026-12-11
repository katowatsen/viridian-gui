#include "LaserCalibration.h"

namespace lasercal {
// Rows must be in increasing current and DAC volts. The last row bounds the table; the
// operating limit is LASER_I_MAX_mA (Laser::maxCurrent_mA).
// DAC volts -> current: MEASURED 2026-12-07 on the dummy load (Schottky diode), DAC set
// directly in 0.1 V steps from 0 to 3.3 V (the DAC maximum; 3.0-3.3 V in calibration
// mode), current read by the user (data: experiments/2026-12-07_dac_calibration/
// dac_to_current.csv). Linear: I = 224.63 mA/V x V + 5.38 mA, residual SD 0.79 mA (4.452 V/A).
// Power: TODO(characterize) PROVISIONAL straight line from the 102.26 mA threshold to
// 250 mW at 663 mA (0.446 W/A); replace with the measured P-I curve.
const LaserCalPoint TABLE[] = {
    // DAC V,     mA,       mW
    {0.0000f,    0.00f,    0.00f},
    {0.1000f,   26.00f,    0.00f},
    {0.2000f,   49.00f,    0.00f},
    {0.3000f,   72.00f,    0.00f},
    {0.4000f,   95.00f,    0.00f},
    {0.4316f,  102.26f,    0.00f},  // threshold (interpolated)
    {0.5000f,  118.00f,    7.02f},
    {0.6000f,  140.00f,   16.83f},
    {0.7000f,  163.00f,   27.08f},
    {0.8000f,  186.00f,   37.33f},
    {0.9000f,  208.00f,   47.14f},
    {1.0000f,  230.00f,   56.95f},
    {1.1000f,  253.00f,   67.21f},
    {1.2000f,  275.00f,   77.01f},
    {1.3000f,  298.00f,   87.27f},
    {1.4000f,  320.00f,   97.08f},
    {1.5000f,  343.00f,  107.33f},
    {1.6000f,  366.00f,  117.59f},
    {1.7000f,  388.00f,  127.39f},
    {1.8000f,  410.00f,  137.20f},
    {1.9000f,  433.00f,  147.46f},
    {2.0000f,  455.00f,  157.27f},
    {2.1000f,  477.00f,  167.07f},
    {2.2000f,  500.00f,  177.33f},
    {2.3000f,  522.00f,  187.14f},
    {2.4000f,  544.00f,  196.95f},
    {2.5000f,  567.00f,  207.20f},
    {2.6000f,  589.00f,  217.01f},
    {2.7000f,  611.00f,  226.82f},
    {2.8000f,  633.00f,  236.62f},
    {2.9000f,  657.00f,  247.32f},  // mean of 656 and 658 (two sessions)
    {3.0000f,  680.00f,  257.58f},
    {3.1000f,  702.00f,  267.39f},
    {3.2000f,  724.00f,  277.20f},
    {3.3000f,  745.00f,  286.56f},  // DAC maximum
};
const size_t TABLE_SIZE = sizeof(TABLE) / sizeof(TABLE[0]);

float maxCurrent_mA() { return TABLE[TABLE_SIZE - 1].current_mA; }

// Linear interpolation of column y at x in column x (x must increase down the table).
static float interpolate(float x, float LaserCalPoint::*xc, float LaserCalPoint::*yc) {
    if (x <= TABLE[0].*xc) return TABLE[0].*yc;
    for (size_t i = 1; i < TABLE_SIZE; i++) {
        const LaserCalPoint &a = TABLE[i - 1];
        const LaserCalPoint &b = TABLE[i];
        if (x <= b.*xc) {
            float span = b.*xc - a.*xc;
            if (span <= 0.0f) return b.*yc;
            float f = (x - a.*xc) / span;
            return a.*yc + f * (b.*yc - a.*yc);
        }
    }
    return TABLE[TABLE_SIZE - 1].*yc;
}

float currentToDacVolts(float current_mA) { return interpolate(current_mA, &LaserCalPoint::current_mA, &LaserCalPoint::dacVolts); }
float currentToPower_mW(float current_mA) { return interpolate(current_mA, &LaserCalPoint::current_mA, &LaserCalPoint::power_mW); }
float dacVoltsToCurrent(float dacVolts) { return interpolate(dacVolts, &LaserCalPoint::dacVolts, &LaserCalPoint::current_mA); }
float maxDacVolts() { return TABLE[TABLE_SIZE - 1].dacVolts; }

}
