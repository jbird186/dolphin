// scope_signature_oled.ino
//
// ESP32: ADC DMA capture -> FFT -> peak detection -> (A, B, B-A, B+A) signature search.
// Each loop() captures one waveform, analyses it, prints the result, and repeats.
//
// Test/tuning mode: set INJECT_SERIAL to 1 to replace the ADC with waveforms streamed over
// serial from a PC (see inject_csv.py), optionally overriding the tunable parameters per frame.
//
// Layout (all logic lives in the headers; this file only wires them together):
//   Config.h            build options, pins, tuning constants
//   SigTypes.h          shared types, SigBuf, tunable parameter set
//   Acquisition.h       stage 1: ADC DMA capture, or serial injection (INJECT_SERIAL)
//   Spectrum.h          stage 2a: windowed zero-padded FFT -> dBV spectrum
//   PeakDetect.h        stage 2b: spectrum -> prominent peaks
//   SignatureSearch.h   stage 2c: peaks -> signatures (with harmonic rejection), sig_analyze()
//   SerialOutput.h      signature printout and binary viewer frame
//   DolphinDisplay.h    OLED status screen (DolphinBitmap.h holds the icon)
//
// Note: everything is outside a namespace and the types live in the headers, so the
// Arduino IDE's automatic prototype generation is happy.

#include <Arduino.h>
#include <vector>

#include "Config.h"
#include "SigTypes.h"
#include "Acquisition.h"
#include "SignatureSearch.h"
#include "SerialOutput.h"
#include "DolphinDisplay.h"

// --- State -----------------------------------------------------------------
static float volts[N_SAMPLES];
int streak = 0;

// ===========================================================================
// Main: acquire, then analyse, forever
// ===========================================================================
static void set_led(bool on) {
    digitalWrite(LED_PIN, on ? LED_ON : LED_OFF);
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    set_led(false);
    Serial.begin(SERIAL_BAUD);
    dolphin_display_begin();
#if INJECT_SERIAL
    Serial.setRxBufferSize(INJECT_RX_BUFFER_BYTES);
#else
    adc_init();
#endif
    delay(STARTUP_DELAY_MS);
}

void loop() {
    size_t n = N_SAMPLES;
    float fs = SAMPLE_RATE_HZ;

#if INJECT_SERIAL
    Serial.println("READY");
    if (!receive_frame(volts, n, fs)) {
        set_led(false);
        dolphin_display_update(false, false);
        Serial.println("ERR bad frame");
        return;
    }
#else
    const uint32_t t0 = micros();
    if (!acquire(volts, n)) {
        set_led(false);
        dolphin_display_update(false, false);
        Serial.println("Acquisition failed");
        delay(ACQ_FAIL_RETRY_DELAY_MS);
        return;
    }
    (void)t0;
#endif

    std::vector<SigSignature> sigs;
    const uint32_t t1 = micros();
    SigBuf<float> mag;
    size_t nbins = 0;
    float df = 0;
    const bool ok = sig_analyze(volts, n, fs, sigs, mag, nbins, df);
    const uint32_t dt = micros() - t1;

    set_led(ok && !sigs.empty());  // reflects this round only: on if a signature was found

    if (sigs.empty()) streak /= STREAK_DECAY_DIVISOR;
    else streak++;

    dolphin_display_update(ok && streak >= STREAK_DETECT_THRESHOLD, ok);
    viewerFrame(volts, n, fs, mag.p, nbins, df, sigs, ok);
#if INJECT_SERIAL
    if (!ok) {
        Serial.println("Analysis failed: out of memory");
    } else {
        sig_print_signatures(sigs);
        Serial.printf("analysis %lu us, min free heap %u bytes\n", static_cast<unsigned long>(dt),
                      static_cast<unsigned>(ESP.getMinFreeHeap()));
    }
#endif
    delay(LOOP_DELAY_MS);
#if INJECT_SERIAL
    Serial.println("DONE");
#endif
}
