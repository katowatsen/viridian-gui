#ifndef PROTOCOL_H
#define PROTOCOL_H
#include <Arduino.h>
#include "../config/BoardConfig.h"

// I2C SDA/SCL levels read at boot (1 = high); see recoverI2cBus() in main.cpp.
struct I2cLineState {
    bool sdaBefore = true, sclBefore = true, sdaAfter = true, sclAfter = true;
    uint8_t clocks = 0;  // recovery clocks sent (0 = bus was free)
};
extern I2cLineState i2cLines;
#include "../control/Laser.h"
#include "../control/Safety.h"
#include "../control/Stage.h"
#include "../control/Sweep.h"
#include "../control/TEC.h"
#include "../control/TIA.h"

// Host link: one JSON object per line over USB serial. See docs/protocol.md.
// The GUI side is gui/src/device/protocol.ts - keep field names in sync.
class Protocol {
public:
    Protocol(Laser &laser, TEC &tec, TIA &tia, Stage &stage, Sweep &sweep, Safety &safety);
    void poll();
    void sendTelemetry();
#if CFG_FAST_CAPTURE
    // Sends the last fastcap::result as cap_start, cap (50 points each), cap_end.
    void sendCapture(bool ok, const char *error, const char *event, float iBefore_mA, float iAfter_mA);
#endif
private:
    Laser &_laser;
    TEC &_tec;
    TIA &_tia;
    Stage &_stage;
    Sweep &_sweep;
    Safety &_safety;
    char _line[256];
    size_t _len;
    bool _overflow;
    void handleLine(const char *line);
    void sendHello();
    void reply(long id, const char *error);
};
#endif
