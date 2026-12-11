#ifndef SWEEP_H
#define SWEEP_H
#include <Arduino.h>
#include "Laser.h"
#include "Stage.h"
#include "TIA.h"

class Sweep {
public:
    enum Mode : uint8_t { IDLE, SWEEP, PEAK };
    struct Point {
        uint16_t index;
        uint16_t count;
        float angle;
        float shg_uW;
        float shg_V;
        float pump_mW;
    };
    struct Done {
        Mode mode;
        bool aborted;
        float peakAngle;
        float peak_uW;
        bool zeroed;
    };

    Sweep(Stage &stage, TIA &tia, Laser &laser);
    // nullptr on success, otherwise the reason.
    const char *start(Mode mode, float start, float stop, float step, float speed, uint32_t dwell_ms, bool zeroAtPeak);
    void abort();
    void update();
    Mode mode() const { return _mode; }
    const char *modeName() const;
    // Each returns true once per event and fills the argument.
    bool takePoint(Point &p);
    bool takeDone(Done &d);
private:
    static const uint16_t MAX_POINTS = 4001;  // 360 deg at one 1/16 microstep = 3201
    Stage &_stage;
    TIA &_tia;
    Laser &_laser;
    Mode _mode;
    float _start, _step, _speed;
    uint16_t _count, _index;
    uint32_t _dwellMs, _arrivedMs;
    bool _dwelling, _returning, _zeroAtPeak;
    float _sum_uW, _sum_V;
    uint16_t _samples;
    uint32_t _lastTiaSample;
    float _bestAngle, _best_uW;
    Point _point;
    bool _pointReady;
    Done _done;
    bool _doneReady;
    float angleAt(uint16_t i) const { return _start + _step * i; }
    void finish(bool aborted, bool zeroed);
};
#endif
