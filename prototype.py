#!/usr/bin/env python3
"""
Scope waveform -> FFT -> peak detection -> (A, B, B-A, B+A) signature search.

Usage:
    python scope_signature_analysis.py scope_5.csv
    python scope_signature_analysis.py scope_5.csv --top-n 15 --prominence 6 --fmax 200000

Input: raw scope CSV (row 1 header, row 2 units, then time[s], volts).
"""
import argparse
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from scipy.signal import find_peaks

AUDIBLE_MAX_HZ = 20_000


# --------------------------------------------------------------------------
# 1. Waveform -> spectrum
# --------------------------------------------------------------------------
def waveform_to_spectrum(path, window="hann", zero_pad_factor=1, rms=True):
    """Raw scope CSV (time, volts) -> DataFrame[freq_hz, mag_dbv]."""
    df = pd.read_csv(path, skiprows=[1])
    df = df.iloc[:, :2].copy()
    df.columns = ["t_s", "v"]
    df = df.dropna(subset=["t_s", "v"])
    t, v = df["t_s"].values, df["v"].values

    dt_values = np.diff(t)
    dt = np.median(dt_values)
    fs = 1 / dt

    relative_jitter = np.std(dt_values) / dt

    if relative_jitter > 1e-3:
        print(
            f"WARNING: Nonuniform sampling detected: "
            f"{relative_jitter:.3%}"
        )

    if np.any(dt_values <= 0):
        raise ValueError("Time values must be strictly increasing.")

    n = len(v)

    v = v - v.mean()                              # remove DC
    w = np.hanning(n) if window == "hann" else np.ones(n)
    nfft = n * zero_pad_factor                    # zero-padding only interpolates
    X = np.fft.rfft(v * w, n=nfft)
    freq = np.fft.rfftfreq(nfft, d=dt)

    amp = np.abs(X) / w.sum()

    if nfft % 2 == 0:
        amp[1:-1] *= 2
    else:
        amp[1:] *= 2

    if rms:
        amp /= np.sqrt(2)

    if rms:
        amp = amp / np.sqrt(2)                    # peak -> Vrms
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
# 3. Signature search: A (audible), B (lowest ultrasonic), B+A, B+A
# --------------------------------------------------------------------------
def find_signatures(
    peaks,
    top_n=12,
    tol_hz=None,
    bin_hz=None,
    audible_min_hz=20,
    bmax_hz=None
):
    """Find (A, B, B-A, B+A) sets among the top_n strongest peaks."""
    if tol_hz is None:
        if bin_hz is None:
            raise ValueError("Provide tol_hz or bin_hz")
        tol_hz = 2 * bin_hz                       # default: +/- 2 FFT bins
    top = peaks.head(top_n)
    f = top["freq_hz"].values
    m = top["mag_dbv"].values
    ranks = np.arange(1, len(top) + 1)

    results = []
    for ia in np.where((f >= audible_min_hz) & (f <= AUDIBLE_MAX_HZ))[0]:
        A = f[ia]
        b_mask = f > AUDIBLE_MAX_HZ

        if bmax_hz is not None:
            b_mask &= f <= bmax_hz

        for ib in np.where(b_mask)[0]:
            B = f[ib]
            i1 = np.argmin(np.abs(f - (B - A)))
            i2 = np.argmin(np.abs(f - (B + A)))
            e1, e2 = f[i1] - (B - A), f[i2] - (B + A)
            if abs(e1) <= tol_hz and abs(e2) <= tol_hz and len({ia, ib, i1, i2}) == 4:
                results.append({
                    "A_hz": A, "B_hz": B, "B-A_hz": f[i1], "B+A_hz": f[i2],
                    "A_dbv": m[ia], "B_dbv": m[ib], "B-A_dbv": m[i1], "B+A_dbv": m[i2],
                    "ranks(A,B,B-A,B+A)": (ranks[ia], ranks[ib], ranks[i1], ranks[i2]),
                    "err_hz(B-A,B+A)": (round(e1, 2), round(e2, 2)),
                    "weakest_dbv": min(m[ia], m[ib], m[i1], m[i2]),
                    "mean_dbv": np.mean([m[ia], m[ib], m[i1], m[i2]]),
                })
    out = pd.DataFrame(results)
    if not out.empty:
        out = out.sort_values("mean_dbv", ascending=False).reset_index(drop=True)
        out.index += 1
        out.index.name = "sig"
    return out


# --------------------------------------------------------------------------
# 4. Plot
# --------------------------------------------------------------------------
def plot_spectrum(df_original, spec_original, spec_filtered,
                  peaks, sigs, path="fft_plot.html"):

    from plotly.subplots import make_subplots

    fig = make_subplots(
        rows=3,
        cols=1,
        subplot_titles=(
            "Original Oscilloscope Waveform (CSV)",
            "Original FFT Spectrum (Unfiltered)",
            "Filtered FFT Spectrum (Analysis)"
        ),
        vertical_spacing=0.10
    )

    # --------------------------------------------------
    # 1. Original CSV waveform (time vs voltage)
    # --------------------------------------------------
    fig.add_trace(
        go.Scatter(
            x=df_original["t_s"],
            y=df_original["v"],
            mode="lines",
            name="Original Waveform",
            line=dict(color="royalblue")
        ),
        row=1, col=1
    )

    # --------------------------------------------------
    # 2. Original FFT spectrum
    # --------------------------------------------------
    fig.add_trace(
        go.Scatter(
            x=spec_original["freq_hz"] / 1e3,
            y=spec_original["mag_dbv"],
            mode="lines",
            name="Original Spectrum",
            line=dict(color="royalblue")
        ),
        row=2, col=1
    )

    # --------------------------------------------------
    # 3. Filtered FFT spectrum
    # --------------------------------------------------
    fig.add_trace(
        go.Scatter(
            x=spec_filtered["freq_hz"] / 1e3,
            y=spec_filtered["mag_dbv"],
            mode="lines",
            name="Filtered Spectrum",
            line=dict(color="royalblue")
        ),
        row=3, col=1
    )

    # Detected peaks
    fig.add_trace(
        go.Scatter(
            x=peaks["freq_hz"] / 1e3,
            y=peaks["mag_dbv"],
            mode="markers",
            name="Detected Peaks",
            marker=dict(size=7, color="gray")
        ),
        row=3, col=1
    )

    # Best signature
    if not sigs.empty:
        best = sigs.iloc[0]

        keys = [
            ("A_hz", "A_dbv", "A"),
            ("B_hz", "B_dbv", "B"),
            ("B-A_hz", "B-A_dbv", "B-A"),
            ("B-A_hz", "B+A_dbv", "B+A")
        ]

        fig.add_trace(
            go.Scatter(
                x=[best[k[0]] / 1e3 for k in keys],
                y=[best[k[1]] for k in keys],
                mode="markers+text",
                name="Best Signature",
                text=[
                    f"{k[2]} {best[k[0]] / 1e3:.2f} kHz"
                    for k in keys
                ],
                textposition="top center",
                marker=dict(size=11, color="red")
            ),
            row=3, col=1
        )

    # --------------------------------------------------
    # Axis labels
    # --------------------------------------------------
    fig.update_xaxes(title_text="Time (s)", row=1, col=1)
    fig.update_yaxes(title_text="Voltage (V)", row=1, col=1)

    fig.update_xaxes(title_text="Frequency (kHz)", row=2, col=1)
    fig.update_yaxes(title_text="Magnitude (dBV)", row=2, col=1)

    fig.update_xaxes(title_text="Frequency (kHz)", row=3, col=1)
    fig.update_yaxes(title_text="Magnitude (dBV)", row=3, col=1)

    fig.update_layout(
        title="Oscilloscope Signal and FFT Analysis",
        height=1300,
        hovermode="closest"
    )

    fig.write_html(path)

# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="raw scope waveform CSV")
    ap.add_argument("--top-n", type=int, default=50, help="strongest peaks to search (default 12)")
    ap.add_argument("--prominence", type=float, default=6, help="min peak prominence in dB (default 6)")
    ap.add_argument("--fmax", type=float, default=None, help="max frequency (Hz) for peak search/plot")
    ap.add_argument("--zero-pad", type=int, default=4, help="zero-padding factor (default 4)")
    ap.add_argument("--tol-bins", type=float, default=1.0, help="match tolerance in FFT bins (default 1)")
    ap.add_argument("--window", choices=["hann", "rect"], default="hann")
    ap.add_argument("--out", default="fft_plot.html", help="output HTML plot")
    ap.add_argument(
        "--bmax",
        type=float,
        default=500000,
        help="maximum frequency for B in Hz (default 500 kHz)"
    )
    args = ap.parse_args()

    spec, df_original = waveform_to_spectrum(
        args.csv,
        zero_pad_factor=args.zero_pad
    )
    fs, n, bin_hz = spec.attrs["fs"], spec.attrs["n"], spec.attrs["true_bin_hz"]
    print(f"fs = {fs/1e3:.1f} kHz | N = {n} | resolution = {bin_hz:.1f} Hz | "
          f"Nyquist = {fs/2/1e3:.1f} kHz")
    if fs / 2 <= AUDIBLE_MAX_HZ:
        print("WARNING: Nyquist <= 20 kHz; ultrasonic content cannot be captured.")

    # Effective maximum analysis frequency
    fmax = args.bmax if args.fmax is None else min(args.bmax, args.fmax)

    # Exclude all components above the frequency limit
    spec_filtered = spec[spec["freq_hz"] <= fmax].reset_index(drop=True)

    # Detect peaks only within the filtered spectrum
    peaks = get_peaks(
        spec_filtered,
        prominence=args.prominence
    )

    print(f"\n{len(peaks)} peaks found. Top {min(15, len(peaks))} by magnitude:")
    show = peaks.head(15).copy()
    show.index += 1
    show.index.name = "rank"
    print(show[["freq_hz", "mag_dbv", "prominence_db"]].round(2).to_string())
    
    sigs = find_signatures(
        peaks,
        top_n=args.top_n,
        tol_hz=args.tol_bins * bin_hz
    )
    print(f"\nSignatures (A, B, B-A, B+A) among top {args.top_n} peaks:")
    sigs = sigs[:1] # print only the strongest signature
    print(sigs.round(2).to_string() if not sigs.empty else "No signatures found")

    plot_spectrum(
        df_original=df_original,
        spec_original=spec,
        spec_filtered=spec_filtered,
        peaks=peaks,
        sigs=sigs,
        path=args.out
    )
    print(f"\nPlot written to {args.out}")


if __name__ == "__main__":
    main()
