// Acquisition.h
//
// Stage 1: data acquisition.
//   Normal build:  ADC continuous (DMA) capture, converted to volts.
//   INJECT_SERIAL: waveforms (and optional parameter overrides) streamed in over serial.
#pragma once

#include <Arduino.h>
#include <cmath>
#include "esp_adc/adc_continuous.h"
#include "Config.h"
#include "SigTypes.h"

#if !INJECT_SERIAL
static adc_continuous_handle_t adcHandle = nullptr;
static uint8_t dmaBuffer[DMA_FRAME_SIZE] __attribute__((aligned(4)));

static void adc_init() {
    adc_continuous_handle_cfg_t handleConfig = {};
    handleConfig.max_store_buf_size = DMA_POOL_SIZE;
    handleConfig.conv_frame_size = DMA_FRAME_SIZE;
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handleConfig, &adcHandle));

    adc_digi_pattern_config_t pattern = {};
    pattern.atten = ADC_ATTEN_DB_12;
    pattern.channel = ADC_CHANNEL;
    pattern.unit = ADC_UNIT_1;
    pattern.bit_width = ADC_BITWIDTH_12;

    adc_continuous_config_t adcConfig = {};
    adcConfig.sample_freq_hz = static_cast<uint32_t>(SAMPLE_RATE_HZ);
    adcConfig.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    adcConfig.format = ADC_DIGI_OUTPUT_FORMAT_TYPE1;
    adcConfig.pattern_num = 1;
    adcConfig.adc_pattern = &pattern;
    ESP_ERROR_CHECK(adc_continuous_config(adcHandle, &adcConfig));
}

// Captures exactly n samples into out[] (converted to volts). Returns false on ADC failure.
static bool acquire(float* out, size_t n) {
    if (adc_continuous_start(adcHandle) != ESP_OK) return false;

    size_t count = 0;
    bool ok = true;
    while (count < n) {
        uint32_t bytesRead = 0;
        const esp_err_t r = adc_continuous_read(adcHandle, dmaBuffer, DMA_FRAME_SIZE, &bytesRead, ADC_READ_TIMEOUT_MS);
        if (r != ESP_OK) {  // includes timeout: ADC is not delivering data
            Serial.printf("ADC error: %d\n", static_cast<int>(r));
            ok = false;
            break;
        }

        const adc_digi_output_data_t* d = reinterpret_cast<const adc_digi_output_data_t*>(dmaBuffer);
        const size_t numResults = bytesRead / sizeof(adc_digi_output_data_t);
        for (size_t i = 0; i < numResults && count < n; ++i) {
            if (d[i].type1.channel == ADC_CHANNEL)
                out[count++] = d[i].type1.data * (ADC_FULL_SCALE_V / ADC_FULL_SCALE_COUNTS);
        }
    }

    adc_continuous_stop(adcHandle);

    // Drop samples still queued in the DMA pool so the next capture starts fresh.
    uint32_t dummy = 0;
    while (adc_continuous_read(adcHandle, dmaBuffer, DMA_FRAME_SIZE, &dummy, ADC_DRAIN_TIMEOUT_MS) == ESP_OK) {}

    return ok;
}
#else  // INJECT_SERIAL
static constexpr size_t INJECT_MAGIC_BYTES = 4;
static constexpr char   INJECT_MAGIC[INJECT_MAGIC_BYTES] = {'S', 'I', 'G', '1'};
static constexpr size_t INJECT_PARAM_COUNT = 6;  // prominence_db, tol_bins, top_n, strong_n, min_strong, b_max_hz

// Frame (little endian): "SIG1" | uint32 n | float fs_hz | float params[6] | float volts[n]
// params = prominence_db, tol_bins, top_n, strong_n, min_strong, b_max_hz; NaN = keep default.
static bool receive_frame(float* out, size_t& n, float& fs) {
    size_t matched = 0;
    while (matched < INJECT_MAGIC_BYTES) {  // resync on the magic bytes
        while (!Serial.available()) delay(INJECT_POLL_DELAY_MS);
        const int c = Serial.read();
        matched = (c == INJECT_MAGIC[matched]) ? matched + 1 : (c == INJECT_MAGIC[0] ? 1 : 0);
    }

    uint32_t hn;
    float hfs, p[INJECT_PARAM_COUNT];
    if (Serial.readBytes(reinterpret_cast<char*>(&hn), sizeof(hn)) != sizeof(hn) ||
        Serial.readBytes(reinterpret_cast<char*>(&hfs), sizeof(hfs)) != sizeof(hfs) ||
        Serial.readBytes(reinterpret_cast<char*>(p), sizeof(p)) != sizeof(p)) return false;

    if (hn < MIN_SAMPLES || hn > N_SAMPLES || (hn & (hn - 1)) != 0) return false;  // power of two <= N_SAMPLES
    if (!(hfs / 2 > AUDIBLE_MAX_HZ)) return false;                       // also rejects NaN
    if (Serial.readBytes(reinterpret_cast<char*>(out), hn * sizeof(float)) != hn * sizeof(float))
        return false;

    sigParams = SIG_DEFAULTS;
    if (!std::isnan(p[0])) sigParams.prominence_db = p[0];
    if (!std::isnan(p[1])) sigParams.tol_bins      = p[1];
    if (!std::isnan(p[2])) sigParams.top_n         = p[2] < 1 ? 1 : static_cast<size_t>(p[2]);
    if (!std::isnan(p[3])) sigParams.strong_n      = p[3] < 0 ? 0 : static_cast<size_t>(p[3]);
    if (!std::isnan(p[4])) sigParams.min_strong    = static_cast<int>(p[4]);
    if (!std::isnan(p[5])) sigParams.b_max_hz      = p[5];

    n = hn;
    fs = hfs;
    return true;
}
#endif
