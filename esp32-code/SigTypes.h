// SigTypes.h
//
// Data types shared by the analysis stages, the heap buffer helper, and the tunable
// parameter set.
#pragma once

#include <stdlib.h>
#include "Config.h"

// --- Types -----------------------------------------------------------------
struct SigPoint {
    float hz;
    float dbv;
};

struct SigSignature {
    SigPoint points[SIG_POINT_COUNT];  // A, B, B-A, B+A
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

// Tunable parameters. In INJECT_SERIAL mode a frame can override them for that analysis.
struct SigParams {
    float  prominence_db;  // min peak prominence
    float  tol_bins;       // B-A / B+A match tolerance, in true FFT bins
    size_t top_n;          // strongest peaks searched for signatures
    size_t strong_n;       // "strong" = within the strong_n most prominent peaks
    int    min_strong;     // of (A, B, B-A, B+A), how many must be strong
    float  b_max_hz;       // max B; also the upper limit of the analysis
};
static const SigParams SIG_DEFAULTS = {
    6.0f,       // prominence_db
    1.0f,       // tol_bins
    25,         // top_n
    10,         // strong_n
    3,          // min_strong
    150000.0f   // b_max_hz
};
static SigParams sigParams = SIG_DEFAULTS;
