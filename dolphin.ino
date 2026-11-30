// scope_signature.ino
//
// ESP32: ADC DMA capture -> FFT -> peak detection -> (A, B, B-A, B+A) signature search.
// Each loop() captures one waveform, analyses it, prints the result, and repeats.
//
// Test/tuning mode: set INJECT_SERIAL to 1 to replace the ADC with waveforms streamed over
// serial from a PC (see inject_csv.py), optionally overriding the tunable parameters per frame.
//
// Note: types are declared before the first function and everything is outside a
// namespace so the Arduino IDE's automatic prototype generation is happy.

#include <Arduino.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numeric>
#include <utility>
#include <vector>

#include "esp_adc/adc_continuous.h"

// --- Acquisition configuration ---------------------------------------------
#ifndef INJECT_SERIAL
#define INJECT_SERIAL 0                     // 1 = take waveforms from serial instead of the ADC
#endif
#define SERIAL_BAUD     115200
#ifndef LED_BUILTIN
#define LED_BUILTIN     2                   // typical ESP32 DevKit; set to your board's LED pin
#endif
#define LED_PIN         LED_BUILTIN
#define LED_ON          HIGH                // use LOW for active-low LEDs
#define LED_OFF         (LED_ON == HIGH ? LOW : HIGH)
#define ADC_CHANNEL     ADC_CHANNEL_6       // GPIO34 (ADC1_CH6)

static constexpr size_t   N_SAMPLES      = 2048;     // per capture; power of two
static constexpr float    SAMPLE_RATE_HZ = 500000.0f;
static constexpr float    ADC_FULL_SCALE_V = 3.3f;   // approx. full scale at 12 dB attenuation
                                                     // (uncalibrated: dBV values are approximate)
static const size_t       DMA_FRAME_SIZE = 256;      // bytes per DMA read
static const size_t       DMA_POOL_SIZE  = 4096;     // DMA ring buffer, bytes

// --- Analysis configuration ------------------------------------------------
static constexpr float AUDIBLE_MIN_HZ = 20.0f;
static constexpr float AUDIBLE_MAX_HZ = 20000.0f;
static const size_t    ZERO_PAD       = 4;          // zero-padding factor (power of two)

// Tunable parameters. In INJECT_SERIAL mode a frame can override them for that analysis.
struct SigParams {
    float  prominence_db;  // min peak prominence
    float  tol_bins;       // B-A / B+A match tolerance, in true FFT bins
    size_t top_n;          // strongest peaks searched for signatures
    size_t strong_n;       // "strong" = within the strong_n most prominent peaks
    int    min_strong;     // of (A, B, B-A, B+A), how many must be strong
    float  b_max_hz;       // max B; also the upper limit of the analysis
};
static const SigParams SIG_DEFAULTS = {6.0f, 1.0f, 50, 10, 3, 500000.0f};
static SigParams sigParams = SIG_DEFAULTS;

static_assert(N_SAMPLES >= 4 && (N_SAMPLES & (N_SAMPLES - 1)) == 0,
              "N_SAMPLES must be a power of two");
static_assert(ZERO_PAD >= 1 && (ZERO_PAD & (ZERO_PAD - 1)) == 0,
              "ZERO_PAD must be a power of two");
static_assert(SAMPLE_RATE_HZ / 2 > AUDIBLE_MAX_HZ,
              "Nyquist must exceed 20 kHz to capture ultrasonic content");

// --- Types -----------------------------------------------------------------
struct SigPoint {
    float hz;
    float dbv;
};

struct SigSignature {
    SigPoint points[4];  // A, B, B-A, B+A
    float    mean_dbv;   // "strength"
};

struct SigCpx {
    float re, im;
};

struct SigPeak {
    float freq_hz;
    float mag_dbv;
    float prominence_db;
};

// Heap buffer; allocation failure is reported, not fatal.
template <typename T>
struct SigBuf {
    T* p = nullptr;
    SigBuf() {}
    ~SigBuf() { release(); }
    SigBuf(const SigBuf&) = delete;
    SigBuf& operator=(const SigBuf&) = delete;

    bool alloc(size_t count) {
        release();
        p = static_cast<T*>(malloc(count * sizeof(T)));
        return p != nullptr;
    }
    void release() {
        free(p);
        p = nullptr;
    }
    T& operator[](size_t i) { return p[i]; }
    const T& operator[](size_t i) const { return p[i]; }
};

static const double SIG_PI = 3.14159265358979323846;

// --- State -----------------------------------------------------------------
static float volts[N_SAMPLES];

// ===========================================================================
// Stage 1: data acquisition
// ===========================================================================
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
        const esp_err_t r = adc_continuous_read(adcHandle, dmaBuffer, DMA_FRAME_SIZE, &bytesRead, 1000);
        if (r != ESP_OK) {  // includes timeout: ADC is not delivering data
            Serial.printf("ADC error: %d\n", static_cast<int>(r));
            ok = false;
            break;
        }

        const adc_digi_output_data_t* d = reinterpret_cast<const adc_digi_output_data_t*>(dmaBuffer);
        const size_t numResults = bytesRead / sizeof(adc_digi_output_data_t);
        for (size_t i = 0; i < numResults && count < n; ++i) {
            if (d[i].type1.channel == ADC_CHANNEL)
                out[count++] = d[i].type1.data * (ADC_FULL_SCALE_V / 4095.0f);
        }
    }

    adc_continuous_stop(adcHandle);

    // Drop samples still queued in the DMA pool so the next capture starts fresh.
    uint32_t dummy = 0;
    while (adc_continuous_read(adcHandle, dmaBuffer, DMA_FRAME_SIZE, &dummy, 0) == ESP_OK) {}

    return ok;
}
#else  // INJECT_SERIAL
// Frame (little endian): "SIG1" | uint32 n | float fs_hz | float params[6] | float volts[n]
// params = prominence_db, tol_bins, top_n, strong_n, min_strong, b_max_hz; NaN = keep default.
static bool receive_frame(float* out, size_t& n, float& fs) {
    static const char magic[4] = {'S', 'I', 'G', '1'};
    size_t matched = 0;
    while (matched < 4) {  // resync on the magic bytes
        while (!Serial.available()) delay(1);
        const int c = Serial.read();
        matched = (c == magic[matched]) ? matched + 1 : (c == magic[0] ? 1 : 0);
    }

    uint32_t hn;
    float hfs, p[6];
    if (Serial.readBytes(reinterpret_cast<char*>(&hn), 4) != 4 ||
        Serial.readBytes(reinterpret_cast<char*>(&hfs), 4) != 4 ||
        Serial.readBytes(reinterpret_cast<char*>(p), sizeof(p)) != sizeof(p)) return false;

    if (hn < 4 || hn > N_SAMPLES || (hn & (hn - 1)) != 0) return false;  // power of two <= N_SAMPLES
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

// ===========================================================================
// Stage 2: analysis
// ===========================================================================

// Iterative radix-2 complex FFT of length M, in place.
// tw[k] = exp(-2*pi*i*k/N), k in [0, N/2), N = 2M (the real-transform length).
static void sig_fft_inplace(SigCpx* z, size_t M, const SigCpx* tw, size_t N) {
    for (size_t i = 1, j = 0; i < M; ++i) {  // bit reversal
        size_t bit = M >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(z[i], z[j]);
    }
    for (size_t len = 2; len <= M; len <<= 1) {
        const size_t half = len >> 1;
        const size_t stride = N / len;
        for (size_t i = 0; i < M; i += len) {
            for (size_t j = 0; j < half; ++j) {
                const SigCpx w = tw[j * stride];
                SigCpx& a = z[i + j];
                SigCpx& b = z[i + j + half];
                const float tr = b.re * w.re - b.im * w.im;
                const float ti = b.re * w.im + b.im * w.re;
                b.re = a.re - tr;
                b.im = a.im - ti;
                a.re += tr;
                a.im += ti;
            }
        }
    }
}

// Hann-windowed, zero-padded, single-sided spectrum in dBV (RMS), truncated to bins with
// freq <= b_max_hz. The real FFT of length N = n*ZERO_PAD is done as one complex FFT of
// length N/2 plus a split step.
static bool sig_compute_spectrum(const float* v, size_t n, float fs,
                                 SigBuf<float>& mag_dbv, size_t& nbins, float& df) {
    const size_t N = n * ZERO_PAD;
    const size_t M = N / 2;
    df = fs / static_cast<float>(N);

    // Bins 0..nbins-1 satisfy k*df <= b_max_hz (a real FFT has bins 0..M)
    nbins = 0;
    while (nbins <= M && static_cast<float>(nbins) * df <= sigParams.b_max_hz) ++nbins;

    SigBuf<SigCpx> tw, z;
    if (!tw.alloc(M) || !z.alloc(M) || !mag_dbv.alloc(nbins)) return false;

    // Twiddles W_N^k, k in [0, M)
    const float dang = static_cast<float>(2.0 * SIG_PI) / static_cast<float>(N);
    for (size_t k = 0; k < M; ++k) {
        const float ang = dang * static_cast<float>(k);
        tw[k].re = std::cos(ang);
        tw[k].im = -std::sin(ang);
    }

    // DC removal
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) sum += v[i];
    const float mean = static_cast<float>(sum / static_cast<double>(n));

    // Symmetric Hann window (0.5 - 0.5*cos(2*pi*i/(n-1))), packed as even/odd complex pairs
    for (size_t k = 0; k < M; ++k) { z[k].re = 0; z[k].im = 0; }
    const float wk = static_cast<float>(2.0 * SIG_PI) / static_cast<float>(n - 1);
    double wsum = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const float w = 0.5f - 0.5f * std::cos(wk * static_cast<float>(i));
        wsum += w;
        const float x = (v[i] - mean) * w;
        if (i & 1) z[i >> 1].im = x; else z[i >> 1].re = x;
    }
    const float wsum_f = static_cast<float>(wsum);

    sig_fft_inplace(z.p, M, tw.p, N);

    // Split step + scaling + dBV
    const float inv_sqrt2 = static_cast<float>(1.0 / std::sqrt(2.0));
    for (size_t k = 0; k < nbins; ++k) {
        float xr, xi;
        if (k == 0) {
            xr = z[0].re + z[0].im;
            xi = 0;
        } else if (k == M) {
            xr = z[0].re - z[0].im;
            xi = 0;
        } else {
            const SigCpx zk = z[k];
            const SigCpx zm = z[M - k];
            const float er = 0.5f * (zk.re + zm.re);   // even part
            const float ei = 0.5f * (zk.im - zm.im);
            const float orr = 0.5f * (zk.im + zm.im);  // odd part
            const float oi = -0.5f * (zk.re - zm.re);
            const SigCpx w = tw[k];
            xr = er + (w.re * orr - w.im * oi);
            xi = ei + (w.re * oi + w.im * orr);
        }
        float amp = std::sqrt(xr * xr + xi * xi) / wsum_f;
        if (k >= 1 && k <= M - 1) amp *= 2;  // single-sided: DC/Nyquist not doubled
        amp *= inv_sqrt2;                    // peak -> Vrms
        mag_dbv[k] = 20.0f * std::log10(std::max(amp, 1e-12f));
    }
    return true;
}

// Median of v[0..m); reorders v
static float sig_median_consume(float* v, size_t m) {
    const size_t k = m / 2;
    std::nth_element(v, v + k, v + m);
    const float hi = v[k];
    if (m & 1) return hi;
    const float lo = *std::max_element(v, v + k);
    return (lo + hi) / 2;
}

// Strict local maxima; plateaus are reported at their midpoint
static std::vector<size_t> sig_local_maxima(const float* x, size_t n) {
    std::vector<size_t> peaks;
    if (n < 3) return peaks;
    size_t i = 1;
    const size_t i_max = n - 1;
    while (i < i_max) {
        if (x[i - 1] < x[i]) {
            size_t ahead = i + 1;
            while (ahead < i_max && x[ahead] == x[i]) ++ahead;
            if (x[ahead] < x[i]) {
                peaks.push_back((i + (ahead - 1)) / 2);
                i = ahead;
            }
        }
        ++i;
    }
    return peaks;
}

// Peak prominence over the whole signal
static float sig_prominence(const float* x, size_t n, size_t peak) {
    const long last = static_cast<long>(n) - 1;
    const long p = static_cast<long>(peak);
    float left_min = x[peak];
    for (long i = p; i >= 0 && x[i] <= x[peak]; --i)
        if (x[i] < left_min) left_min = x[i];
    float right_min = x[peak];
    for (long i = p; i <= last && x[i] <= x[peak]; ++i)
        if (x[i] < right_min) right_min = x[i];
    return x[peak] - std::max(left_min, right_min);
}

// Peaks with height >= median + prominence_db and prominence >= prominence_db,
// sorted by magnitude, descending.
static bool sig_get_peaks(const float* mag, size_t nbins, float df, std::vector<SigPeak>& out) {
    out.clear();
    float floor_db;
    {
        SigBuf<float> tmp;
        if (!tmp.alloc(nbins)) return false;
        std::copy(mag, mag + nbins, tmp.p);
        floor_db = sig_median_consume(tmp.p, nbins);
    }
    const float hmin = floor_db + sigParams.prominence_db;

    const std::vector<size_t> cand = sig_local_maxima(mag, nbins);
    for (size_t i = 0; i < cand.size(); ++i) {
        const size_t p = cand[i];
        if (!(mag[p] >= hmin)) continue;
        const float prom = sig_prominence(mag, nbins, p);
        if (!(prom >= sigParams.prominence_db)) continue;
        SigPeak pk = {static_cast<float>(p) * df, mag[p], prom};
        out.push_back(pk);
    }
    std::stable_sort(out.begin(), out.end(),
                     [](const SigPeak& a, const SigPeak& b) { return a.mag_dbv > b.mag_dbv; });
    return true;
}

static std::vector<SigSignature> sig_find_signatures(const std::vector<SigPeak>& peaks, float tol_hz) {
    std::vector<SigSignature> sigs;
    const size_t top_n = std::min(sigParams.top_n, peaks.size());
    if (top_n == 0) return sigs;

    // Prominence rank (1 = most prominent) across all peaks; ties keep magnitude order.
    std::vector<size_t> order(peaks.size());
    std::iota(order.begin(), order.end(), static_cast<size_t>(0));
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return peaks[a].prominence_db > peaks[b].prominence_db;
    });
    std::vector<size_t> prom_rank(peaks.size());
    for (size_t r = 0; r < order.size(); ++r) prom_rank[order[r]] = r + 1;

    std::vector<float> f(top_n), m(top_n);
    for (size_t i = 0; i < top_n; ++i) {
        f[i] = peaks[i].freq_hz;
        m[i] = peaks[i].mag_dbv;
    }

    std::vector<size_t> a_idx, b_idx;
    for (size_t i = 0; i < top_n; ++i) {
        if (f[i] >= AUDIBLE_MIN_HZ && f[i] <= AUDIBLE_MAX_HZ) a_idx.push_back(i);
        if (f[i] > AUDIBLE_MAX_HZ && f[i] <= sigParams.b_max_hz) b_idx.push_back(i);
    }

    // Index of the peak closest to target (first on ties)
    auto closest = [&](float target) -> size_t {
        size_t best = 0;
        float best_d = std::fabs(f[0] - target);
        for (size_t i = 1; i < top_n; ++i) {
            const float d = std::fabs(f[i] - target);
            if (d < best_d) { best_d = d; best = i; }
        }
        return best;
    };

    for (size_t x = 0; x < a_idx.size(); ++x) {
        for (size_t y = 0; y < b_idx.size(); ++y) {
            const size_t ia = a_idx[x], ib = b_idx[y];
            const float A = f[ia], B = f[ib];
            const size_t i1 = closest(B - A);
            const size_t i2 = closest(B + A);
            if (std::fabs(f[i1] - (B - A)) > tol_hz || std::fabs(f[i2] - (B + A)) > tol_hz) continue;

            const size_t mem[4] = {ia, ib, i1, i2};
            bool distinct = true;
            for (int u = 0; u < 4; ++u)
                for (int w = u + 1; w < 4; ++w)
                    if (mem[u] == mem[w]) distinct = false;
            if (!distinct) continue;

            int strength = 0;
            for (int u = 0; u < 4; ++u) strength += (prom_rank[mem[u]] <= sigParams.strong_n);
            if (strength < sigParams.min_strong) continue;

            SigSignature s;
            float sum = 0;
            for (int u = 0; u < 4; ++u) {
                s.points[u].hz = f[mem[u]];
                s.points[u].dbv = m[mem[u]];
                sum += m[mem[u]];
            }
            s.mean_dbv = sum / 4;
            sigs.push_back(s);
        }
    }

    // Best first; stable so ties keep discovery order
    std::stable_sort(sigs.begin(), sigs.end(),
                     [](const SigSignature& a, const SigSignature& b) { return a.mean_dbv > b.mean_dbv; });
    return sigs;
}

// Waveform -> signatures, best first. Returns false if out of memory.
static bool sig_analyze(const float* v, size_t n, float fs_hz, std::vector<SigSignature>& out) {
    out.clear();

    SigBuf<float> mag;
    size_t nbins = 0;
    float df = 0;
    if (!sig_compute_spectrum(v, n, fs_hz, mag, nbins, df)) return false;

    std::vector<SigPeak> peaks;
    if (!sig_get_peaks(mag.p, nbins, df, peaks)) return false;
    mag.release();

    // The tolerance is in true FFT bins (before zero-padding)
    out = sig_find_signatures(peaks, sigParams.tol_bins * fs_hz / static_cast<float>(n));
    return true;
}

static void sig_print_signatures(const std::vector<SigSignature>& sigs) {
    if (sigs.empty()) {
        Serial.println("No signatures found");
        return;
    }
    static const char* names[4] = {"A", "B", "B-A", "B+A"};
    for (size_t i = 0; i < sigs.size(); ++i) {
        Serial.printf("%u: ", static_cast<unsigned>(i + 1));
        for (int k = 0; k < 4; ++k)
            Serial.printf("%s=%.2f Hz (%.1f dBV)%s", names[k],
                          static_cast<double>(sigs[i].points[k].hz),
                          static_cast<double>(sigs[i].points[k].dbv), k < 3 ? "  " : "");
        Serial.printf(" | strength %.1f dBV\n", static_cast<double>(sigs[i].mean_dbv));
    }
}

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
#if INJECT_SERIAL
    Serial.setRxBufferSize(4096);
#else
    adc_init();
#endif
    delay(500);
}

void loop() {
    size_t n = N_SAMPLES;
    float fs = SAMPLE_RATE_HZ;

#if INJECT_SERIAL
    Serial.println("READY");
    if (!receive_frame(volts, n, fs)) {
        set_led(false);
        Serial.println("ERR bad frame");
        return;
    }
#else
    const uint32_t t0 = micros();
    if (!acquire(volts, n)) {
        set_led(false);
        Serial.println("Acquisition failed");
        delay(1000);
        return;
    }
    Serial.printf("capture %lu us\n", static_cast<unsigned long>(micros() - t0));
#endif

    std::vector<SigSignature> sigs;
    const uint32_t t1 = micros();
    const bool ok = sig_analyze(volts, n, fs, sigs);
    const uint32_t dt = micros() - t1;

    set_led(ok && !sigs.empty());  // reflects this round only: on if a signature was found

    if (!ok) {
        Serial.println("Analysis failed: out of memory");
    } else {
        sig_print_signatures(sigs);
        Serial.printf("analysis %lu us, min free heap %u bytes\n", static_cast<unsigned long>(dt),
                      static_cast<unsigned>(ESP.getMinFreeHeap()));
    }
#if INJECT_SERIAL
    Serial.println("DONE");
#endif
}
