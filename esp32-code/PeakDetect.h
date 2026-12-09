// PeakDetect.h
//
// Stage 2b: spectrum -> list of prominent peaks, strongest first.
#pragma once

#include <algorithm>
#include <vector>
#include "SigTypes.h"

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
