#ifndef FAST_CAPTURE_H
#define FAST_CAPTURE_H
#include <Arduino.h>
#include <functional>

// EXPERIMENT (2026-12-05, not committed): high-rate capture of the laser current sense
// pins (Vs+ on A0, Vs- on A1) around a laser ramp end, for overshoot on a 100 us scale.
//
// The ADC1 DMA ("continuous") driver samples A0 and A1 alternately at SAMPLE_HZ, i.e. one
// pair every 25 us; PAIRS_PER_BIN pairs are averaged into one point (1 = every pair, 25 us). While it runs
// (about pre + post time) the normal ADC readings pause: ADC1 cannot run oneshot and DMA
// at once, so A0-A3 (thermistor and TIA included) are released and taken back afterwards.
// The TEC holds its last drive and the safety checks do not run during the capture.
namespace fastcap {
constexpr uint32_t SAMPLE_HZ = 80000;      // conversions per second, A0 and A1 together
constexpr uint8_t PAIRS_PER_BIN = 1;       // every pair kept: 25 us per point (the ADC's limit)
constexpr uint32_t BIN_US = 1000000UL * 2 * PAIRS_PER_BIN / SAMPLE_HZ;  // 25 us
constexpr uint16_t MAX_BINS = 4000;        // 100 ms at 25 us

struct Result {
    uint16_t n = 0;          // points
    uint16_t trigger = 0;    // index of the first point after the event
    float binUs = 0;         // measured spacing of the points, us
    uint32_t overflows = 0;  // DMA pool overflows (samples lost) - should be 0
    float vp_mV[MAX_BINS];
    float vn_mV[MAX_BINS];
};

// Armed by the cap.arm command; main.cpp starts the capture near the next ramp end.
struct Arm {
    bool armed = false;
    uint32_t preUs = 30000;
    uint32_t postUs = 170000;
};
extern Arm arm;
extern Result result;

// Runs the capture. tick() is called between DMA reads (it runs the laser ramp) and
// returns true once the event has happened; the capture then continues for postUs.
// Gives up after timeoutMs without the event. Fills `result`; false on error.
bool run(uint32_t preUs, uint32_t postUs, uint32_t timeoutMs, const std::function<bool()> &tick,
         const char **error);
}  // namespace fastcap
#endif
