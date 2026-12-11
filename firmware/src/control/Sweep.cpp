#include "Sweep.h"
#include "../config/BoardConfig.h"

Sweep::Sweep(Stage &stage, TIA &tia, Laser &laser)
    : _stage(stage), _tia(tia), _laser(laser), _mode(IDLE), _start(0), _step(0), _speed(1),
      _count(0), _index(0), _dwellMs(300), _arrivedMs(0), _dwelling(false), _returning(false),
      _zeroAtPeak(false), _sum_uW(0), _sum_V(0), _samples(0), _lastTiaSample(0),
      _bestAngle(0), _best_uW(-1), _pointReady(false), _doneReady(false) {}

const char *Sweep::start(Mode mode, float start, float stop, float step, float speed, uint32_t dwell_ms, bool zeroAtPeak) {
    if (_mode != IDLE) return "sweep in progress";
    if (mode == IDLE) return "bad mode";
    if (isnan(start) || isnan(stop) || !(step > 0.0f)) return "step must be positive";
    if (!(speed > 0.0f)) return "speed must be positive";
    if (dwell_ms < 50 || dwell_ms > 60000) return "dwell must be 50-60000 ms";
    if (step < _stage.resolution() * 0.999f) return "step is smaller than one motor step";
    if (!_stage.inTravel(start) || !_stage.inTravel(stop)) return "range outside stage travel";
    float n = floorf(fabsf(stop - start) / step + 1e-4f) + 1.0f;
    if (n > MAX_POINTS) return "too many points";

    _start = start;
    _step = stop >= start ? step : -step;
    _speed = speed;
    _count = static_cast<uint16_t>(n);
    _index = 0;
    _dwellMs = dwell_ms;
    _dwelling = false;
    _returning = false;
    _zeroAtPeak = zeroAtPeak;
    _best_uW = -1.0f;
    _bestAngle = start;
    _pointReady = false;
    _doneReady = false;
    const char *err = _stage.moveTo(angleAt(0), _speed);
    if (err) return err;
    _mode = mode;
    return nullptr;
}

void Sweep::abort() {
    if (_mode == IDLE) return;
    _stage.stop();
    finish(true, false);
}

void Sweep::finish(bool aborted, bool zeroed) {
    _done.mode = _mode;
    _done.aborted = aborted;
    _done.peakAngle = _bestAngle;
    _done.peak_uW = _best_uW;
    _done.zeroed = zeroed;
    _doneReady = true;
    _mode = IDLE;
}

void Sweep::update() {
    if (_mode == IDLE || _stage.isMoving()) return;

    if (_returning) {
        bool zeroed = _zeroAtPeak && _stage.setZeroHere() == nullptr;
        finish(false, zeroed);
        return;
    }
    uint32_t now = millis();
    if (!_dwelling) {
        _dwelling = true;
        _arrivedMs = now;
        _sum_uW = 0.0f;
        _sum_V = 0.0f;
        _samples = 0;
        _lastTiaSample = _tia.sampleCount();
        return;
    }
    uint32_t waited = now - _arrivedMs;
    // First half of the dwell is settling time; average readings from the second half.
    uint32_t n = _tia.sampleCount();
    if (n != _lastTiaSample) {
        _lastTiaSample = n;
        if (waited >= _dwellMs / 2) {
            _sum_uW += _tia.getOpticalPower_uW();
            _sum_V += _tia.getVoltage();
            _samples++;
        }
    }
    // With the temporary ADC bypass and the ADC silent there are no samples; record 0
    // so the stage can still be exercised (see CFG_LASER_WITHOUT_ADC).
    const bool noAdc = CFG_LASER_WITHOUT_ADC && !_tia.adcOk();
    if (waited < _dwellMs || (_samples == 0 && !noAdc)) {
        if (waited > _dwellMs + 2000) abort();  // photodiode ADC stopped updating
        return;
    }

    _point.index = _index;
    _point.count = _count;
    _point.angle = _stage.angle();  // where the motor actually is, not the request
    _point.shg_uW = _samples ? _sum_uW / _samples : 0.0f;
    _point.shg_V = _samples ? _sum_V / _samples : 0.0f;
    _point.pump_mW = _laser.power_mW();
    _pointReady = true;
    if (_point.shg_uW > _best_uW) {
        _best_uW = _point.shg_uW;
        _bestAngle = _point.angle;
    }
    _dwelling = false;
    _index++;
    if (_index < _count) {
        if (_stage.moveTo(angleAt(_index), _speed)) abort();
    } else if (_mode == PEAK) {
        _returning = true;
        if (_stage.moveTo(_bestAngle, _speed)) abort();
    } else {
        finish(false, false);
    }
}

bool Sweep::takePoint(Point &p) {
    if (!_pointReady) return false;
    p = _point;
    _pointReady = false;
    return true;
}

bool Sweep::takeDone(Done &d) {
    if (!_doneReady) return false;
    d = _done;
    _doneReady = false;
    return true;
}

const char *Sweep::modeName() const {
    return _mode == SWEEP ? "sweep" : _mode == PEAK ? "peak" : "idle";
}
