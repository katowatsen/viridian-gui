#include "FastCapture.h"
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_adc/adc_continuous.h>
#include "esp32-hal-periman.h"

namespace fastcap {
Arm arm;
Result result;

namespace {
volatile uint32_t s_overflows = 0;
bool IRAM_ATTR onOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *) {
    s_overflows++;
    return false;
}

// Mean raw counts per bin, before conversion to mV.
float s_rawP[MAX_BINS];
float s_rawN[MAX_BINS];

float toMilliVolts(adc_cali_handle_t cali, float raw) {
    // The calibration maps integer counts; interpolate between neighbours for the mean.
    int lo = static_cast<int>(floorf(raw));
    int v0 = 0, v1 = 0;
    adc_cali_raw_to_voltage(cali, constrain(lo, 0, 4095), &v0);
    adc_cali_raw_to_voltage(cali, constrain(lo + 1, 0, 4095), &v1);
    return v0 + (v1 - v0) * (raw - lo);
}
}  // namespace

bool run(uint32_t preUs, uint32_t postUs, uint32_t timeoutMs, const std::function<bool()> &tick,
         const char **error) {
    const uint32_t binNominalUs = 1000000UL * 2 * PAIRS_PER_BIN / SAMPLE_HZ;
    const uint16_t preBins = preUs / binNominalUs;
    const uint16_t postBins = postUs / binNominalUs;
    const uint16_t total = preBins + postBins;
    *error = nullptr;
    if (total == 0 || total > MAX_BINS) {
        *error = "capture too long";
        return false;
    }

    const int gpioP = digitalPinToGPIONumber(A0);
    const int gpioN = digitalPinToGPIONumber(A1);
    adc_unit_t unit;
    adc_channel_t chP, chN;
    if (adc_continuous_io_to_channel(gpioP, &unit, &chP) != ESP_OK || unit != ADC_UNIT_1 ||
        adc_continuous_io_to_channel(gpioN, &unit, &chN) != ESP_OK || unit != ADC_UNIT_1) {
        *error = "A0/A1 not on ADC1";
        return false;
    }
    // Release every ADC1 pin from oneshot mode; the last one frees the oneshot unit.
    const uint8_t adc1Pins[] = {A0, A1, A2, A3};
    for (uint8_t p : adc1Pins) perimanClearPinBus(digitalPinToGPIONumber(p));

    adc_continuous_handle_t h = nullptr;
    adc_cali_handle_t cali = nullptr;
    adc_continuous_handle_cfg_t hcfg = {};
    hcfg.max_store_buf_size = 16384;                  // ~50 ms of headroom
    hcfg.conv_frame_size = 8 * SOC_ADC_DIGI_RESULT_BYTES;  // 4 pairs (100 us) per DMA frame
    if (adc_continuous_new_handle(&hcfg, &h) != ESP_OK) {
        *error = "adc_continuous_new_handle failed";
        return false;
    }
    adc_digi_pattern_config_t pattern[2] = {};
    pattern[0].atten = ADC_ATTEN_DB_12;
    pattern[0].channel = chP;
    pattern[0].unit = ADC_UNIT_1;
    pattern[0].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
    pattern[1] = pattern[0];
    pattern[1].channel = chN;
    adc_continuous_config_t dcfg = {};
    dcfg.pattern_num = 2;
    dcfg.adc_pattern = pattern;
    dcfg.sample_freq_hz = SAMPLE_HZ;
    dcfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    dcfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    adc_continuous_evt_cbs_t cbs = {};
    cbs.on_pool_ovf = onOverflow;
    adc_cali_curve_fitting_config_t ccfg = {};
    ccfg.unit_id = ADC_UNIT_1;
    ccfg.atten = ADC_ATTEN_DB_12;
    ccfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_continuous_config(h, &dcfg) != ESP_OK || adc_continuous_register_event_callbacks(h, &cbs, nullptr) != ESP_OK ||
        adc_cali_create_scheme_curve_fitting(&ccfg, &cali) != ESP_OK) {
        *error = "adc config failed";
        adc_continuous_deinit(h);
        return false;
    }

    s_overflows = 0;
    uint8_t buf[256];
    float sumP = 0, sumN = 0;
    uint8_t nP = 0, nN = 0;
    uint32_t bins = 0;       // bins completed (ring index = bins % total)
    int32_t trigBin = -1;    // bins completed when the event was seen
    bool ok = true;
    adc_continuous_start(h);
    const uint32_t t0 = micros();
    uint32_t tFirst = 0, tLast = 0;

    while (true) {
        // Drain everything the DMA has finished, then let the caller run its step.
        uint32_t got = 0;
        while (adc_continuous_read(h, buf, sizeof(buf), &got, 0) == ESP_OK && got > 0) {
            for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= got; i += SOC_ADC_DIGI_RESULT_BYTES) {
                auto *d = reinterpret_cast<adc_digi_output_data_t *>(&buf[i]);
                uint32_t ch = d->type2.channel, v = d->type2.data;
                if (ch == static_cast<uint32_t>(chP)) {
                    sumP += v;
                    nP++;
                } else if (ch == static_cast<uint32_t>(chN)) {
                    sumN += v;
                    nN++;
                }
                if (nP >= PAIRS_PER_BIN && nN >= PAIRS_PER_BIN) {
                    uint16_t k = bins % total;
                    s_rawP[k] = sumP / nP;
                    s_rawN[k] = sumN / nN;
                    sumP = sumN = 0;
                    nP = nN = 0;
                    if (bins == 0) tFirst = micros();
                    tLast = micros();
                    bins++;
                }
            }
        }
        if (trigBin < 0) {
            if (tick()) trigBin = bins;
            else if (micros() - t0 > timeoutMs * 1000UL) {
                *error = "no event before the capture timed out";
                ok = false;
                break;
            }
        } else {
            tick();  // keep the ramp state machine running as usual
            if (bins >= static_cast<uint32_t>(trigBin) + postBins) break;
        }
    }
    adc_continuous_stop(h);
    adc_continuous_deinit(h);

    if (ok) {
        // Unroll the ring: the last `n` bins, oldest first.
        uint16_t n = bins < total ? bins : total;
        uint32_t first = bins - n;
        for (uint16_t i = 0; i < n; i++) {
            uint16_t k = (first + i) % total;
            result.vp_mV[i] = toMilliVolts(cali, s_rawP[k]);
            result.vn_mV[i] = toMilliVolts(cali, s_rawN[k]);
        }
        result.n = n;
        result.trigger = static_cast<uint16_t>(trigBin - first);
        result.binUs = bins > 1 ? static_cast<float>(tLast - tFirst) / (bins - 1) : binNominalUs;
        result.overflows = s_overflows;
    }
    adc_cali_delete_scheme_curve_fitting(cali);
    return ok;
}
}  // namespace fastcap
