// SignatureSearch.h
//
// Stage 2c: peaks -> (A, B, B-A, B+A) signatures, with harmonic-family rejection,
// plus sig_analyze(), which runs the whole waveform -> signatures pipeline.
#pragma once

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>
#include "Config.h"
#include "SigTypes.h"
#include "Spectrum.h"
#include "PeakDetect.h"

// Find audible fundamentals with substantial harmonic evidence across ALL detected
// peaks, before the signature search truncates to top_n. Require a resolved,
// observed fundamental; missing fundamentals and unresolved bass are not inferred.
static std::vector<float> sig_harmonic_fundamentals(const std::vector<SigPeak>& peaks,
                                                  float true_bin_hz, float padded_bin_hz) {
    std::vector<float> families;
    if (!HARMONIC_REJECT_ENABLED) return families;
    std::vector<float> frequencies;
    for (const SigPeak& p : peaks)
        if (p.mag_dbv >= HARMONIC_MIN_DBV) frequencies.push_back(p.freq_hz);
    std::sort(frequencies.begin(), frequencies.end());
    if (frequencies.empty()) return families;

    auto nearest = [&](float target) -> float {
        auto it = std::lower_bound(frequencies.begin(), frequencies.end(), target);
        float best = it == frequencies.end() ? frequencies.back() : *it;
        if (it != frequencies.begin() && std::fabs(*(it - 1) - target) < std::fabs(best - target))
            best = *(it - 1);
        return best;
    };
    const float base_tol = HARMONIC_TOL_BINS * true_bin_hz;
    for (float seed : frequencies) {
        if (seed < std::max(AUDIBLE_MIN_HZ, HARMONIC_MIN_SEED_BINS * true_bin_hz)) continue;
        if (seed > AUDIBLE_MAX_HZ) break;
        float fundamental = seed;
        // Refine spacing using the harmonic peaks. On the first pass allow for
        // seed quantization, which otherwise multiplies with harmonic order.
        for (int pass = 0; pass < HARMONIC_REFINE_PASSES; ++pass) {
            double numerator = 0, denominator = 0;
            for (int h = 1; h <= HARMONIC_MAX_ORDER; ++h) {
                const float target = h * fundamental;
                if (target > frequencies.back() + base_tol) break;
                const float tolerance = std::min(HARMONIC_REFINE_MAX_FRAC * fundamental,
                    base_tol + (pass == 0 ? h * padded_bin_hz * HARMONIC_SEED_QUANT_BINS : 0.0f));
                const float observed = nearest(target);
                if (std::fabs(observed - target) <= tolerance) {
                    numerator += h * static_cast<double>(observed);
                    denominator += h * h;
                }
            }
            if (denominator > 0) fundamental = static_cast<float>(numerator / denominator);
        }
        const float tolerance = std::min(base_tol, HARMONIC_MAX_TOL_FRAC * fundamental);
        if (fundamental < AUDIBLE_MIN_HZ || fundamental > AUDIBLE_MAX_HZ ||
            std::fabs(seed - fundamental) > tolerance) continue;
        int count = 0, low_count = 0;
        for (int h = 1; h <= HARMONIC_MAX_ORDER; ++h) {
            const float target = h * fundamental;
            if (target > frequencies.back() + tolerance) break;
            if (std::fabs(nearest(target) - target) <= tolerance) {
                ++count;
                if (h <= HARMONIC_LOW_ORDER_MAX) ++low_count;
            }
        }
        if (count >= HARMONIC_MIN_PEAKS && low_count >= HARMONIC_MIN_LOW_PEAKS)
            families.push_back(fundamental);
    }
    return families;
}

// Reject only a complete quartet explained by ONE confirmed audible family.
// Six distinct family peaks guarantee evidence beyond the four candidate peaks.
static bool sig_is_harmonic_signature(const float* frequencies, const size_t* members,
                                      const std::vector<float>& families, float true_bin_hz) {
    for (float fundamental : families) {
        const float tolerance = std::min(HARMONIC_TOL_BINS * true_bin_hz, HARMONIC_MAX_TOL_FRAC * fundamental);
        bool all_match = true;
        for (int u = 0; u < SIG_POINT_COUNT; ++u) {
            const float frequency = frequencies[members[u]];
            const float order = std::round(frequency / fundamental);
            if (order < 1 || order > HARMONIC_MAX_ORDER ||
                std::fabs(frequency - order * fundamental) > tolerance) {
                all_match = false;
                break;
            }
        }
        if (all_match) return true;
    }
    return false;
}

static std::vector<SigSignature> sig_find_signatures(const std::vector<SigPeak>& peaks, float tol_hz,
                                                           float true_bin_hz, float padded_bin_hz) {
    std::vector<SigSignature> sigs;
    const size_t top_n = std::min(sigParams.top_n, peaks.size());
    if (top_n == 0) return sigs;

    const std::vector<float> families = sig_harmonic_fundamentals(peaks, true_bin_hz, padded_bin_hz);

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

            if (B - A < A) continue;

            const size_t mem[SIG_POINT_COUNT] = {ia, ib, i1, i2};
            bool distinct = true;
            for (int u = 0; u < SIG_POINT_COUNT; ++u)
                for (int w = u + 1; w < SIG_POINT_COUNT; ++w)
                    if (mem[u] == mem[w]) distinct = false;
            if (!distinct) continue;
            if (sig_is_harmonic_signature(f.data(), mem, families, true_bin_hz)) continue;

            int strength = 0;
            for (int u = 0; u < SIG_POINT_COUNT; ++u) strength += (prom_rank[mem[u]] <= sigParams.strong_n);
            if (strength < sigParams.min_strong) continue;

            SigSignature s;
            float sum = 0;
            for (int u = 0; u < SIG_POINT_COUNT; ++u) {
                s.points[u].hz = f[mem[u]];
                s.points[u].dbv = m[mem[u]];
                sum += m[mem[u]];
            }
            s.mean_dbv = sum / SIG_POINT_COUNT;

            if (s.points[0].dbv > s.points[1].dbv) continue;

            if (!(s.mean_dbv >= SIGNATURE_MIN_DBV)) continue;
            sigs.push_back(s);
        }
    }

    // Best first; stable so ties keep discovery order
    std::stable_sort(sigs.begin(), sigs.end(),
                     [](const SigSignature& a, const SigSignature& b) { return a.mean_dbv > b.mean_dbv; });
    return sigs;
}

// Waveform -> signatures, best first. Returns false if out of memory.
static bool sig_analyze(const float* v, size_t n, float fs_hz, std::vector<SigSignature>& out,
                        SigBuf<float>& mag, size_t& nbins, float& df) {
    out.clear();

    if (!sig_compute_spectrum(v, n, fs_hz, mag, nbins, df)) return false;

    std::vector<SigPeak> peaks;
    if (!sig_get_peaks(mag.p, nbins, df, peaks)) return false;

    // The tolerance is in true FFT bins (before zero-padding)
    const float true_bin_hz = fs_hz / static_cast<float>(n);
    out = sig_find_signatures(peaks, sigParams.tol_bins * true_bin_hz, true_bin_hz, df);
    return true;
}
