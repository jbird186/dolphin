// Spectrum.h
//
// Stage 2a: Hann-windowed, zero-padded FFT -> single-sided dBV spectrum.
#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include "Config.h"
#include "SigTypes.h"

static const double SIG_PI = 3.14159265358979323846;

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
        mag_dbv[k] = 20.0f * std::log10(std::max(amp, MIN_AMPLITUDE_V));
    }
    return true;
}
