// Config.h
//
// Build options, hardware mapping and tuning constants.
// Everything you would normally tune lives here. Wire-format constants live next to the
// code that defines the format (Acquisition.h, SerialOutput.h).
#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// --- Build mode ------------------------------------------------------------
#ifndef INJECT_SERIAL
#define INJECT_SERIAL 0                     // 1 = take waveforms from serial instead of the ADC
#endif

// --- Board -----------------------------------------------------------------
#define SERIAL_BAUD     921600
#ifndef LED_BUILTIN
#define LED_BUILTIN     2                   // typical ESP32 DevKit; set to your board's LED pin
#endif
#define LED_PIN         LED_BUILTIN
#define LED_ON          HIGH                // use LOW for active-low LEDs
#define LED_OFF         (LED_ON == HIGH ? LOW : HIGH)
#define ADC_CHANNEL     ADC_CHANNEL_6       // GPIO34 (ADC1_CH6)

// --- Acquisition configuration ---------------------------------------------
static constexpr size_t   N_SAMPLES      = 4096;     // per capture; power of two
static constexpr size_t   MIN_SAMPLES    = 4;        // smallest valid capture length (power of two)
static constexpr float    SAMPLE_RATE_HZ = 500000.0f;
static constexpr float    ADC_FULL_SCALE_V = 3.3f;   // approx. full scale at 12 dB attenuation
                                                     // (uncalibrated: dBV values are approximate)
static constexpr float    ADC_FULL_SCALE_COUNTS = 4095.0f;  // 12-bit ADC: largest raw reading
static const size_t       DMA_FRAME_SIZE = 256;      // bytes per DMA read
static const size_t       DMA_POOL_SIZE  = 4096;     // DMA ring buffer, bytes
static constexpr uint32_t ADC_READ_TIMEOUT_MS  = 1000;  // a read slower than this = ADC failure
static constexpr uint32_t ADC_DRAIN_TIMEOUT_MS = 0;     // non-blocking read when flushing the DMA pool

// INJECT_SERIAL mode only
static constexpr size_t   INJECT_RX_BUFFER_BYTES = 4096;  // Serial RX buffer
static constexpr uint32_t INJECT_POLL_DELAY_MS   = 1;     // wait between polls for incoming bytes

// --- Analysis configuration ------------------------------------------------
static constexpr float AUDIBLE_MIN_HZ = 20.0f;
static constexpr float AUDIBLE_MAX_HZ = 20000.0f;
static const size_t    ZERO_PAD       = 4;          // zero-padding factor (power of two)
static constexpr float SIGNATURE_MIN_DBV = -45.0f;  // min mean dBV of A, B, B-A, B+A (inclusive)
static constexpr float MIN_AMPLITUDE_V = 1e-12f;    // floor applied before log10 (-240 dBV)
static constexpr int   SIG_POINT_COUNT = 4;         // points per signature: A, B, B-A, B+A

// Harmonic rejection: independent of the six-field serial tuning protocol.
static constexpr bool HARMONIC_REJECT_ENABLED = true;
static constexpr int HARMONIC_MAX_ORDER = 64;
static constexpr int HARMONIC_MIN_PEAKS = 6;       // includes the observed fundamental
static constexpr int HARMONIC_MIN_LOW_PEAKS = 3;   // among orders 1..HARMONIC_LOW_ORDER_MAX
static constexpr float HARMONIC_MIN_DBV = -65.0f; // ignore very faint FFT artifacts
static constexpr float HARMONIC_TOL_BINS = 0.5f;  // true bins, not zero-padded bins
static constexpr int HARMONIC_LOW_ORDER_MAX = 8;          // "low" harmonic orders are 1..this
static constexpr float HARMONIC_MIN_SEED_BINS = 4.0f;     // a seed must be >= this many true bins above DC
static constexpr int HARMONIC_REFINE_PASSES = 3;          // fundamental-refinement iterations
static constexpr float HARMONIC_REFINE_MAX_FRAC = 0.20f;  // refinement tolerance cap, fraction of fundamental
static constexpr float HARMONIC_SEED_QUANT_BINS = 0.5f;   // first-pass allowance per order, in zero-padded bins
static constexpr float HARMONIC_MAX_TOL_FRAC = 0.08f;     // match tolerance cap, fraction of fundamental

// --- Viewer output ---------------------------------------------------------
// Only the spectrum sent to the viewer is cropped. Detection still uses the original range.
static constexpr float VIEWER_MAX_HZ = 100000.0f;

// --- Main loop -------------------------------------------------------------
static constexpr uint32_t STARTUP_DELAY_MS        = 500;   // end of setup()
static constexpr uint32_t ACQ_FAIL_RETRY_DELAY_MS = 1000;  // after a failed capture
static constexpr uint32_t LOOP_DELAY_MS           = 20;    // end of every successful round
static constexpr int STREAK_DECAY_DIVISOR    = 2;  // streak is divided by this on a round with no signature
static constexpr int STREAK_DETECT_THRESHOLD = 3;  // streak needed before the display reports a detection

static_assert(N_SAMPLES >= MIN_SAMPLES && (N_SAMPLES & (N_SAMPLES - 1)) == 0,
              "N_SAMPLES must be a power of two");
static_assert(ZERO_PAD >= 1 && (ZERO_PAD & (ZERO_PAD - 1)) == 0,
              "ZERO_PAD must be a power of two");
static_assert(SAMPLE_RATE_HZ / 2 > AUDIBLE_MAX_HZ,
              "Nyquist must exceed 20 kHz to capture ultrasonic content");
