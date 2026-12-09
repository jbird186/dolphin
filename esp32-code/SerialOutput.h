// SerialOutput.h
//
// Everything written to the serial port: the human-readable signature list
// (INJECT_SERIAL mode) and the binary frame consumed by the PC viewer.
#pragma once

#include <Arduino.h>
#include <string.h>
#include <vector>
#include "Config.h"
#include "SigTypes.h"

static void sig_print_signatures(const std::vector<SigSignature>& sigs) {
    if (sigs.empty()) {
        Serial.println("No signatures found");
        return;
    }
    static const char* names[SIG_POINT_COUNT] = {"A", "B", "B-A", "B+A"};
    for (size_t i = 0; i < sigs.size(); ++i) {
        Serial.printf("%u: ", static_cast<unsigned>(i + 1));
        for (int k = 0; k < SIG_POINT_COUNT; ++k)
            Serial.printf("%s=%.2f Hz (%.1f dBV)%s", names[k],
                          static_cast<double>(sigs[i].points[k].hz),
                          static_cast<double>(sigs[i].points[k].dbv), k < SIG_POINT_COUNT - 1 ? "  " : "");
        Serial.printf(" | strength %.1f dBV\n", static_cast<double>(sigs[i].mean_dbv));
    }
}

// --- Viewer wire format constants ---
static constexpr char     VIEWER_MAGIC[] = "DFFT0001";
static constexpr size_t   VIEWER_MAGIC_BYTES = sizeof(VIEWER_MAGIC) - 1;  // excludes the NUL
static constexpr size_t   VIEWER_FIELD_BYTES = 4;  // every field is a 32-bit little-endian uint32/float32
static constexpr size_t   VIEWER_PAYLOAD_HEADER_BYTES = 6 * VIEWER_FIELD_BYTES;  // sequence, fs, n, bins,
                                                                                 // total_signatures, analysis_ok
static constexpr size_t   VIEWER_SIGNATURE_BYTES = (2 * SIG_POINT_COUNT + 1) * VIEWER_FIELD_BYTES;  // (Hz,dBV)*4 + mean
static constexpr uint32_t CRC32_INIT = 0xffffffffU;
static constexpr uint32_t CRC32_POLY_REFLECTED = 0xedb88320U;

// Viewer protocol: DFFT0001 | uint32 payload_bytes | uint32 CRC32 | payload.
// All fields little endian, floats IEEE754 float32 (ESP32 native format).
// Payload: uint32 sequence, float fs, uint32 n, uint32 bins,
// uint32 total_signatures, uint32 analysis_ok; volts[n]; dBV[bins];
// best signature if total_signatures > 0: (Hz,dBV)*4, mean_dBV.
// Only the display spectrum is cropped. Detection still uses the original range.
static uint32_t viewerCrc(const uint8_t* p, size_t n) {
    uint32_t crc = CRC32_INIT;
    while (n--) {
        crc ^= *p++;
        for (int b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ (CRC32_POLY_REFLECTED & (0U - (crc & 1U)));
    }
    return ~crc;
}

static void viewerFrame(const float* v, size_t n, float fs,
                        const float* mag, size_t nbins, float df,
                        const std::vector<SigSignature>& sigs, bool ok) {
    static uint32_t sequence = 0;
    ++sequence;
    size_t visible = 0;
    if (ok) while (visible < nbins && visible * df <= VIEWER_MAX_HZ) ++visible;
    const uint32_t bytes = VIEWER_PAYLOAD_HEADER_BYTES + VIEWER_FIELD_BYTES * (n + visible) +
                           (sigs.empty() ? 0 : VIEWER_SIGNATURE_BYTES);
    SigBuf<uint8_t> payload;
    if (!payload.alloc(bytes)) return;
    uint8_t* cursor = payload.p;
    auto put = [&](const void* ptr, size_t count) {
        memcpy(cursor, ptr, count);
        cursor += count;
    };
    const uint32_t count = n, bins = visible, signatures = sigs.size(), valid = ok ? 1 : 0;
    put(&sequence, VIEWER_FIELD_BYTES); put(&fs, VIEWER_FIELD_BYTES);
    put(&count, VIEWER_FIELD_BYTES); put(&bins, VIEWER_FIELD_BYTES);
    put(&signatures, VIEWER_FIELD_BYTES); put(&valid, VIEWER_FIELD_BYTES);
    put(v, n * VIEWER_FIELD_BYTES);
    if (visible) put(mag, visible * VIEWER_FIELD_BYTES);
    if (!sigs.empty()) {
        for (int i = 0; i < SIG_POINT_COUNT; ++i) {
            put(&sigs[0].points[i].hz, VIEWER_FIELD_BYTES);
            put(&sigs[0].points[i].dbv, VIEWER_FIELD_BYTES);
        }
        put(&sigs[0].mean_dbv, VIEWER_FIELD_BYTES);
    }
    const uint32_t crc = viewerCrc(payload.p, bytes);
    Serial.write(reinterpret_cast<const uint8_t*>(VIEWER_MAGIC), VIEWER_MAGIC_BYTES);
    Serial.write(reinterpret_cast<const uint8_t*>(&bytes), VIEWER_FIELD_BYTES);
    Serial.write(reinterpret_cast<const uint8_t*>(&crc), VIEWER_FIELD_BYTES);
    Serial.write(payload.p, bytes);
}
