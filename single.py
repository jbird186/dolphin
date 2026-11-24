#!/usr/bin/env python3
"""
Scope waveform -> FFT -> peak detection -> (A, B, B-A, B+A) signature search.

Usage:
    python scope_signature_analysis.py scope_5.csv
    python scope_signature_analysis.py scope_5.csv --top-n 15 --prominence 6 --fmax 200000
    python scope_signature_analysis.py scope_5.csv --n-sigs 5     # show 5 best signatures
    python scope_signature_analysis.py scope_5.csv --n-sigs 0     # show all signatures

Input: raw scope CSV (row 1 header, row 2 units, then time[s], volts).
"""
import argparse
import logging
from dataclasses import dataclass
from typing import Optional

import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots
from scipy.signal import find_peaks

log = logging.getLogger(__name__)

AUDIBLE_MAX_HZ = 20_000
TOP_PEAKS_SHOWN = 15


# --------------------------------------------------------------------------
# Configuration / result containers
# --------------------------------------------------------------------------
@dataclass
class AnalysisConfig:
    """All tunable parameters of the pipeline."""
    top_n: int = 50                 # strongest peaks searched for signatures
    prominence: float = 6.0         # min peak prominence (dB)
    fmax: Optional[float] = None    # max frequency for peak search/plot (Hz)
    zero_pad: int = 4               # zero-padding factor
    tol_bins: float = 1.0           # match tolerance in FFT bins
    window: str = "hann"            # "hann" or "rect"
    bmax: float = 500_000           # max frequency for B (Hz)
    strong_n: Optional[int] = 10    # "strong" = within this many most prominent peaks
    min_strong: int = 2             # of (B, B-A, B+A), how many must be strong (0 = off)
    strong_include_a: bool = False  # also count A toward the strong check


@dataclass
class AnalysisResult:
    """Everything produced by analysing one file."""
    df_original: pd.DataFrame       # raw waveform (t_s, v)
    spec: pd.DataFrame              # full spectrum
    spec_filtered: pd.DataFrame     # spectrum limited to the analysis range
    peaks: pd.DataFrame
    sigs: pd.DataFrame              # ALL signatures found, best first
    fs: float
    n: int
    bin_hz: float

    @property
    def detected(self) -> bool:
        return not self.sigs.empty


# --------------------------------------------------------------------------
# 1. Waveform -> spectrum
# --------------------------------------------------------------------------
def _read_first_waveform_block(path):
    """Return the first contiguous block of numeric (time, volts) rows.

    Skips any header/units rows at the top, then stops at the first row that is
    not numeric in both columns. This handles files with a different number of
    header rows, and files where a second dataset (e.g. an exported FFT) is
    appended below the waveform.
    """
    raw = pd.read_csv(path, header=None, dtype=str, usecols=[0, 1])
    num = raw.apply(pd.to_numeric, errors="coerce")
    valid = num.notna().all(axis=1).to_numpy()

    if not valid.any():
        raise ValueError("No numeric (time, volts) rows found.")

    start = int(valid.argmax())                      # first numeric row
    after = ~valid[start:]                           # non-numeric rows after it
    stop = start + int(after.argmax()) if after.any() else len(valid)

    df = num.iloc[start:stop].reset_index(drop=True)
    df.columns = ["t_s", "v"]
    return df


def waveform_to_spectrum(path, window="hann", zero_pad_factor=1, rms=True):
    """Raw scope CSV (time, volts) -> (DataFrame[freq_hz, mag_dbv], raw waveform df)."""
    df = _read_first_waveform_block(path)
    t, v = df["t_s"].values, df["v"].values

    if len(t) < 2:
        raise ValueError("Not enough samples.")

    dt_values = np.diff(t)
    if np.any(dt_values <= 0):
        raise ValueError("Time values must be strictly increasing.")

    dt = np.median(dt_values)
    fs = 1 / dt

    relative_jitter = np.std(dt_values) / dt
    if relative_jitter > 1e-3:
        log.warning("Nonuniform sampling detected: %.3f%%", relative_jitter * 100)

    n = len(v)
    nfft = n * zero_pad_factor                    # zero-padding only interpolates

    v = v - v.mean()                              # remove DC
    w = np.hanning(n) if window == "hann" else np.ones(n)
    X = np.fft.rfft(v * w, n=nfft)
    freq = np.fft.rfftfreq(nfft, d=dt)

    # Amplitude, corrected for window gain, single-sided
    amp = np.abs(X) / w.sum()
    if nfft % 2 == 0:
        amp[1:-1] *= 2                            # DC and Nyquist are not doubled
    else:
        amp[1:] *= 2
    if rms:
        amp /= np.sqrt(2)                         # peak -> Vrms

    mag_dbv = 20 * np.log10(np.maximum(amp, 1e-12))

    out = pd.DataFrame({"freq_hz": freq, "mag_dbv": mag_dbv})
    out.attrs.update(fs=fs, n=n, true_bin_hz=fs / n)
    return out, df


# --------------------------------------------------------------------------
# 2. Peak detection
# --------------------------------------------------------------------------
def get_peaks(df, prominence=10, fmax_hz=None):
    """Peaks sorted by magnitude (descending). fmax_hz limits the search range."""
    if fmax_hz is not None:
        df = df[df["freq_hz"] <= fmax_hz].reset_index(drop=True)
    floor = df["mag_dbv"].median()
    idx, props = find_peaks(df["mag_dbv"].values, prominence=prominence,
                            height=floor + prominence)
    p = df.iloc[idx].copy()
    p["prominence_db"] = props["prominences"]
    return p.sort_values("mag_dbv", ascending=False).reset_index(drop=True)


# --------------------------------------------------------------------------
# 3. Signature search: A (audible), B (ultrasonic), B-A, B+A
# --------------------------------------------------------------------------
def find_signatures(peaks, top_n=12, tol_hz=None, bin_hz=None,
                    audible_min_hz=20, bmax_hz=None,
                    strong_n=None, min_strong=2, strong_include_a=False):
    """Find (A, B, B-A, B+A) sets among the top_n strongest peaks.

    If strong_n is given, a signature is kept only if at least `min_strong`
    of (B, B-A, B+A) rank within the `strong_n` most prominent peaks overall.
    With strong_include_a, A is counted too (min_strong then ranges 0-4).
    """
    max_members = 4 if strong_include_a else 3
    if not 0 <= min_strong <= max_members:
        raise ValueError(f"min_strong must be between 0 and {max_members}")
    if tol_hz is None:
        if bin_hz is None:
            raise ValueError("Provide tol_hz or bin_hz")
        tol_hz = 2 * bin_hz                       # default: +/- 2 FFT bins

    top = peaks.head(top_n)
    f = top["freq_hz"].values
    m = top["mag_dbv"].values
    ranks = np.arange(1, len(top) + 1)

    # Prominence rank (1 = most prominent) over ALL peaks, aligned with `top`
    use_strong = strong_n is not None and min_strong > 0
    if use_strong:
        prom_ranks = (peaks["prominence_db"]
                      .rank(ascending=False, method="first")
                      .astype(int).head(top_n).values)

    a_indices = np.where((f >= audible_min_hz) & (f <= AUDIBLE_MAX_HZ))[0]
    b_mask = f > AUDIBLE_MAX_HZ
    if bmax_hz is not None:
        b_mask &= f <= bmax_hz
    b_indices = np.where(b_mask)[0]

    results = []
    for ia in a_indices:
        A = f[ia]
        for ib in b_indices:
            B = f[ib]
            i1 = np.argmin(np.abs(f - (B - A)))
            i2 = np.argmin(np.abs(f - (B + A)))
            e1, e2 = f[i1] - (B - A), f[i2] - (B + A)
            if abs(e1) > tol_hz or abs(e2) > tol_hz or len({ia, ib, i1, i2}) != 4:
                continue

            members = (ia, ib, i1, i2) if strong_include_a else (ib, i1, i2)
            if use_strong:
                n_strong = sum(int(prom_ranks[i]) <= strong_n for i in members)
                if n_strong < min_strong:
                    continue

            levels = [m[ia], m[ib], m[i1], m[i2]]
            row = {
                "A_hz": A, "B_hz": B, "B-A_hz": f[i1], "B+A_hz": f[i2],
                "A_dbv": m[ia], "B_dbv": m[ib], "B-A_dbv": m[i1], "B+A_dbv": m[i2],
                "ranks(A,B,B-A,B+A)": tuple(int(ranks[i]) for i in (ia, ib, i1, i2)),
                "err_hz(B-A,B+A)": (round(e1, 2), round(e2, 2)),
                "weakest_dbv": min(levels),
                "mean_dbv": np.mean(levels),
            }
            if use_strong:
                label = ("prom_ranks(A,B,B-A,B+A)" if strong_include_a
                         else "prom_ranks(B,B-A,B+A)")
                row[label] = tuple(int(prom_ranks[i]) for i in members)
                row["n_strong"] = n_strong
            results.append(row)

    out = pd.DataFrame(results)
    if not out.empty:
        out = out.sort_values("mean_dbv", ascending=False).reset_index(drop=True)
        out.index += 1
        out.index.name = "sig"
    return out


# --------------------------------------------------------------------------
# 4. Pipeline entry point (reusable, no printing / plotting)
# --------------------------------------------------------------------------
def analyze_file(path, cfg: Optional[AnalysisConfig] = None) -> AnalysisResult:
    """Run waveform -> spectrum -> peaks -> signatures on one CSV file."""
    cfg = cfg or AnalysisConfig()

    spec, df_original = waveform_to_spectrum(
        path, window=cfg.window, zero_pad_factor=cfg.zero_pad
    )
    fs, n, bin_hz = spec.attrs["fs"], spec.attrs["n"], spec.attrs["true_bin_hz"]

    if fs / 2 <= AUDIBLE_MAX_HZ:
        log.warning("Nyquist <= 20 kHz; ultrasonic content cannot be captured.")

    # Effective maximum analysis frequency
    fmax = cfg.bmax if cfg.fmax is None else min(cfg.bmax, cfg.fmax)
    spec_filtered = spec[spec["freq_hz"] <= fmax].reset_index(drop=True)

    peaks = get_peaks(spec_filtered, prominence=cfg.prominence)
    sigs = find_signatures(
        peaks,
        top_n=cfg.top_n,
        tol_hz=cfg.tol_bins * bin_hz,
        bmax_hz=cfg.bmax,
        strong_n=cfg.strong_n,
        min_strong=cfg.min_strong,
        strong_include_a=cfg.strong_include_a,
    )
    return AnalysisResult(df_original, spec, spec_filtered, peaks, sigs,
                          fs, n, bin_hz)


# --------------------------------------------------------------------------
# 5. Plot
# --------------------------------------------------------------------------
def plot_spectrum(df_original, spec_original, spec_filtered, peaks, sigs,
                  path="fft_plot.html"):
    fig = make_subplots(
        rows=3, cols=1,
        subplot_titles=(
            "Original Oscilloscope Waveform (CSV)",
            "Original FFT Spectrum (Unfiltered)",
            "Filtered FFT Spectrum (Analysis)",
        ),
        vertical_spacing=0.10,
    )

    line = dict(color="royalblue")
    fig.add_trace(go.Scatter(x=df_original["t_s"], y=df_original["v"],
                             mode="lines", name="Original Waveform", line=line),
                  row=1, col=1)
    fig.add_trace(go.Scatter(x=spec_original["freq_hz"] / 1e3,
                             y=spec_original["mag_dbv"],
                             mode="lines", name="Original Spectrum", line=line),
                  row=2, col=1)
    fig.add_trace(go.Scatter(x=spec_filtered["freq_hz"] / 1e3,
                             y=spec_filtered["mag_dbv"],
                             mode="lines", name="Filtered Spectrum", line=line),
                  row=3, col=1)
    fig.add_trace(go.Scatter(x=peaks["freq_hz"] / 1e3, y=peaks["mag_dbv"],
                             mode="markers", name="Detected Peaks",
                             marker=dict(size=7, color="gray")),
                  row=3, col=1)

    # Best signature
    if not sigs.empty:
        best = sigs.iloc[0]
        keys = [("A_hz", "A_dbv", "A"),
                ("B_hz", "B_dbv", "B"),
                ("B-A_hz", "B-A_dbv", "B-A"),
                ("B+A_hz", "B+A_dbv", "B+A")]
        fig.add_trace(go.Scatter(
            x=[best[f] / 1e3 for f, _, _ in keys],
            y=[best[d] for _, d, _ in keys],
            mode="markers+text",
            name="Best Signature",
            text=[f"{lbl} {best[f] / 1e3:.2f} kHz" for f, _, lbl in keys],
            textposition="top center",
            marker=dict(size=11, color="red"),
        ), row=3, col=1)

    fig.update_xaxes(title_text="Time (s)", row=1, col=1)
    fig.update_yaxes(title_text="Voltage (V)", row=1, col=1)
    for row in (2, 3):
        fig.update_xaxes(title_text="Frequency (kHz)", row=row, col=1)
        fig.update_yaxes(title_text="Magnitude (dBV)", row=row, col=1)

    fig.update_layout(title="Oscilloscope Signal and FFT Analysis",
                      height=1300, hovermode="closest")
    fig.write_html(path)


# --------------------------------------------------------------------------
# CLI helpers (shared with the batch layer)
# --------------------------------------------------------------------------
def add_analysis_args(ap: argparse.ArgumentParser) -> None:
    """Register the pipeline parameters on an argument parser."""
    d = AnalysisConfig()
    ap.add_argument("--top-n", type=int, default=d.top_n,
                    help="strongest peaks to search (default %(default)s)")
    ap.add_argument("--prominence", type=float, default=d.prominence,
                    help="min peak prominence in dB (default %(default)s)")
    ap.add_argument("--fmax", type=float, default=d.fmax,
                    help="max frequency (Hz) for peak search/plot")
    ap.add_argument("--zero-pad", type=int, default=d.zero_pad,
                    help="zero-padding factor (default %(default)s)")
    ap.add_argument("--tol-bins", type=float, default=d.tol_bins,
                    help="match tolerance in FFT bins (default %(default)s)")
    ap.add_argument("--window", choices=["hann", "rect"], default=d.window)
    ap.add_argument("--bmax", type=float, default=d.bmax,
                    help="maximum frequency for B in Hz (default %(default)s)")
    ap.add_argument("--strong-n", type=int, default=d.strong_n,
                    help="a peak is 'strong' if within this many most prominent "
                         "peaks (default %(default)s)")
    ap.add_argument("--min-strong", type=int, default=d.min_strong,
                    help="min number of (B, B-A, B+A) that must be strong, 0-3; "
                         "0 disables the check (default %(default)s)")
    ap.add_argument("--strong-include-a", action="store_true",
                    help="also count A toward the strong-peak check "
                         "(--min-strong then ranges 0-4)")


def config_from_args(args: argparse.Namespace) -> AnalysisConfig:
    return AnalysisConfig(
        top_n=args.top_n, prominence=args.prominence, fmax=args.fmax,
        zero_pad=args.zero_pad, tol_bins=args.tol_bins, window=args.window,
        bmax=args.bmax, strong_n=args.strong_n, min_strong=args.min_strong,
        strong_include_a=args.strong_include_a,
    )


def print_report(res: AnalysisResult, cfg: AnalysisConfig, n_sigs: int) -> None:
    print(f"fs = {res.fs / 1e3:.1f} kHz | N = {res.n} | "
          f"resolution = {res.bin_hz:.1f} Hz | Nyquist = {res.fs / 2e3:.1f} kHz")

    shown_n = min(TOP_PEAKS_SHOWN, len(res.peaks))
    print(f"\n{len(res.peaks)} peaks found. Top {shown_n} by magnitude:")
    show = res.peaks.head(TOP_PEAKS_SHOWN).copy()
    show.index += 1
    show.index.name = "rank"
    print(show[["freq_hz", "mag_dbv", "prominence_db"]].round(2).to_string())

    shown = res.sigs if n_sigs <= 0 else res.sigs.head(n_sigs)
    print(f"\nSignatures (A, B, B-A, B+A) among top {cfg.top_n} peaks "
          f"(showing {len(shown)} of {len(res.sigs)}):")
    print(shown.round(2).to_string() if not shown.empty else "No signatures found")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="raw scope waveform CSV")
    add_analysis_args(ap)
    ap.add_argument("--n-sigs", type=int, default=1,
                    help="number of signatures to display, best first; "
                         "0 = all (default %(default)s)")
    ap.add_argument("--out", default="fft_plot.html", help="output HTML plot")
    args = ap.parse_args(argv)

    logging.basicConfig(level=logging.WARNING, format="%(levelname)s: %(message)s")

    cfg = config_from_args(args)
    res = analyze_file(args.csv, cfg)
    print_report(res, cfg, args.n_sigs)

    plot_spectrum(res.df_original, res.spec, res.spec_filtered,
                  res.peaks, res.sigs, path=args.out)
    print(f"\nPlot written to {args.out}")


if __name__ == "__main__":
    main()
