#include <Arduino.h>
#include <Wire.h>
#include "comms/Protocol.h"
#include "config/BoardConfig.h"
#include "control/Laser.h"
#include "control/Safety.h"
#include "control/Stage.h"
#include "control/Sweep.h"
#include "control/TEC.h"
#include "control/TIA.h"
#include "control/TecOutput.h"
#include "drivers/ADC.h"
#include "drivers/DAC.h"
#if CFG_FAST_CAPTURE
#include "drivers/FastCapture.h"
#endif

ADC adc;
DAC dac;
HBridgeTecOutput tecOutput;
Laser laser(dac);
TEC tec(adc, tecOutput);
TIA tia(adc);
Stage stage;
Sweep sweep(stage, tia, laser);
Safety safety(adc, laser, tec, sweep);
Protocol protocol(laser, tec, tia, stage, sweep, safety);

static uint32_t lastControlMs = 0;
// Bus line levels before Wire takes the pins, and after any recovery; sent in hello.
I2cLineState i2cLines;

// Frees a device left holding SDA low mid-byte (e.g. after a power glitch): up to
// 9 SCL clocks with SDA released, then a STOP. Records the line levels it saw.
static void recoverI2cBus() {
    pinMode(SDA, INPUT_PULLUP);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(10);
    i2cLines.sdaBefore = digitalRead(SDA);
    i2cLines.sclBefore = digitalRead(SCL);
    i2cLines.clocks = 0;
    if (i2cLines.sclBefore && !i2cLines.sdaBefore) {
        pinMode(SCL, OUTPUT_OPEN_DRAIN);
        while (i2cLines.clocks < 9 && !digitalRead(SDA)) {
            digitalWrite(SCL, LOW);
            delayMicroseconds(5);
            digitalWrite(SCL, HIGH);
            delayMicroseconds(5);
            i2cLines.clocks++;
        }
        // STOP: SDA low -> high while SCL is high.
        pinMode(SDA, OUTPUT_OPEN_DRAIN);
        digitalWrite(SDA, LOW);
        delayMicroseconds(5);
        digitalWrite(SCL, HIGH);
        delayMicroseconds(5);
        digitalWrite(SDA, HIGH);
        delayMicroseconds(5);
        pinMode(SDA, INPUT_PULLUP);
        pinMode(SCL, INPUT_PULLUP);
        delayMicroseconds(10);
    }
    i2cLines.sdaAfter = digitalRead(SDA);
    i2cLines.sclAfter = digitalRead(SCL);
}
static uint32_t lastTelemetryMs = 0;

void setup() {
    Serial.begin(115200);
    recoverI2cBus();
    Wire.begin();
    Wire.setClock(cfg::I2C_HZ);
    // The DAC is zeroed first so the laser driver sees 0 V as early as possible.
    dac.begin();
    laser.begin();
    adc.begin();
    tec.begin();
    stage.begin();
    // If loop() stalls for 5 s the task watchdog resets the board; the TEC pins then
    // float and the DRV8871's pull-downs put the bridge in coast (off).
    enableLoopWDT();
    lastControlMs = millis();
}

// Nothing in this loop blocks: each module does a small step and returns.
#if CFG_FAST_CAPTURE
// EXPERIMENT: once armed (cap.arm), start a 100 us capture when the ramp is within the
// pre-trigger time of its end. The capture runs the ramp itself on the usual control
// period, so the laser sees exactly the ramp it always does; the event is the ramp
// reaching its target. Safety checks and the TEC loop pause for the capture (~0.2 s).
static void maybeCapture() {
    if (!fastcap::arm.armed) return;
    const Laser::State s = laser.state();
    if (s != Laser::RAMPING && s != Laser::RAMP_DOWN) return;
    float remainingMs = fabsf(laser.target_mA() - laser.current_mA()) / cfg::LASER_RAMP_mA_PER_S * 1000.0f;
    if (remainingMs > fastcap::arm.preUs / 1000.0f) return;
    fastcap::arm.armed = false;
    const bool up = s == Laser::RAMPING;
    const float before = laser.current_mA();
    const char *err = nullptr;
    bool ok = fastcap::run(fastcap::arm.preUs, fastcap::arm.postUs, 2000, [&]() {
        uint32_t now = millis();
        if (now - lastControlMs >= cfg::CONTROL_PERIOD_MS) {
            float dt = (now - lastControlMs) / 1000.0f;
            lastControlMs = now;
            laser.update(dt);
        }
        return laser.state() == Laser::ON || laser.state() == Laser::OFF;
    }, &err);
    adc.restart();
    protocol.sendCapture(ok, err, up ? "ramp_up" : "ramp_down", before, laser.current_mA());
}
#endif

void loop() {
#if CFG_FAST_CAPTURE
    maybeCapture();
#endif
    adc.update();
    tec.update();
    stage.update();
    protocol.poll();

    uint32_t now = millis();
    if (now - lastControlMs >= cfg::CONTROL_PERIOD_MS) {
        float dt = (now - lastControlMs) / 1000.0f;
        lastControlMs = now;
        safety.check();
        laser.update(dt);
        sweep.update();
    }
    if (now - lastTelemetryMs >= cfg::TELEMETRY_PERIOD_MS) {
        lastTelemetryMs = now;
        protocol.sendTelemetry();
    }
}
