#include "TecOutput.h"
#include "../config/BoardConfig.h"

bool HBridgeTecOutput::begin() {
    bool ok = ledcAttach(cfg::PIN_TEC_IN1, cfg::TEC_PWM_HZ, cfg::TEC_PWM_BITS) &&
              ledcAttach(cfg::PIN_TEC_IN2, cfg::TEC_PWM_HZ, cfg::TEC_PWM_BITS);
    off();
    return ok;
}

void HBridgeTecOutput::set(float command) {
    uint32_t now = millis();
    float dt = _lastMs == 0 ? 0.0f : min((now - _lastMs) / 1000.0f, 0.2f);
    _lastMs = now;

    float target = isnan(command) ? 0.0f : constrain(command, minCommand(), maxCommand());
    if (fabsf(target) < cfg::TEC_DEADBAND) target = 0.0f;
    // Changing direction: ramp to 0 first, then stay there for the dwell.
    if (target * _applied < 0.0f) target = 0.0f;
    int8_t dir = target > 0.0f ? 1 : target < 0.0f ? -1 : 0;
    if (_applied == 0.0f && dir != 0 && dir != _lastDir && _lastDir != 0 &&
        now - _zeroSinceMs < cfg::TEC_REVERSE_DWELL_MS)
        target = 0.0f;

    float step = cfg::TEC_SLEW_PER_S * dt;
    float next = _applied + constrain(target - _applied, -step, step);
    // Snap to 0 rather than linger at a duty inside the deadband.
    if (fabsf(next) < cfg::TEC_DEADBAND && fabsf(target) < cfg::TEC_DEADBAND) next = 0.0f;
    if (next == 0.0f && _applied != 0.0f) _zeroSinceMs = now;
    if (next != 0.0f) _lastDir = next > 0.0f ? 1 : -1;
    _applied = next;
    write(_applied);
}

void HBridgeTecOutput::off() {
    if (_applied != 0.0f) _zeroSinceMs = millis();
    _applied = 0.0f;
    write(0.0f);
}

void HBridgeTecOutput::write(float duty) {
    uint32_t full = (1u << cfg::TEC_PWM_BITS) - 1;
    uint32_t counts = static_cast<uint32_t>(lroundf(fabsf(duty) * full));
    if (counts == 0) {
        // Coast; the DRV8871 sleeps after 1 ms.
        ledcWrite(cfg::PIN_TEC_IN1, 0);
        ledcWrite(cfg::PIN_TEC_IN2, 0);
        return;
    }
    // Drive/brake (slow decay, datasheet 7.3.1): the driving input is held high and the
    // other is high only for the off-time, so the bridge brakes (both high) instead of
    // coasting. The inputs are then never both low, so it cannot fall asleep, and it
    // wakes at any duty (waking needs an input high for 5 us, more than a short pulse).
    bool driveIn1 = (duty > 0.0f) == cfg::TEC_HEAT_IS_IN1;
    uint8_t held = driveIn1 ? cfg::PIN_TEC_IN1 : cfg::PIN_TEC_IN2;
    uint8_t pulsed = driveIn1 ? cfg::PIN_TEC_IN2 : cfg::PIN_TEC_IN1;
    ledcWrite(held, full);
    ledcWrite(pulsed, full - counts);
}

float HBridgeTecOutput::minCommand() const { return -cfg::TEC_MAX_COOL_DRIVE; }
float HBridgeTecOutput::maxCommand() const { return cfg::TEC_MAX_HEAT_DRIVE; }
