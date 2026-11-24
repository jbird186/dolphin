#!/usr/bin/env python3
"""
Batch layer on top of scope_signature_analysis.

Scans a directory for CSV files, runs the existing single-file pipeline on each,
and reports the percentage of files in which at least one (A, B, B-A, B+A)
signature was detected.

Usage:
    python scope_batch_analysis.py ./captures
    python scope_batch_analysis.py ./captures --recursive --report summary.csv
    python scope_batch_analysis.py ./captures --top-n 15 --prominence 8 --tol-bins 2
"""
import argparse
import logging
from pathlib import Path

import pandas as pd

from single import (
    AnalysisConfig,
    add_analysis_args,
    analyze_file,
    config_from_args,
)


def find_csv_files(directory, recursive=False):
    """Sorted list of *.csv files (extension match is case-insensitive)."""
    root = Path(directory)
    if not root.is_dir():
        raise NotADirectoryError(f"Not a directory: {root}")
    candidates = root.rglob("*") if recursive else root.iterdir()
    return sorted(p for p in candidates if p.is_file() and p.suffix.lower() == ".csv")


def analyze_directory(directory, cfg=None, recursive=False, verbose=True):
    """Run the pipeline on every CSV in `directory`.

    Returns a per-file summary DataFrame with columns:
        file, status ('detected' | 'not_detected' | 'error'),
        n_signatures, A_hz, B_hz, mean_dbv, error
    A failure on one file never aborts the batch.
    """
    cfg = cfg or AnalysisConfig()
    files = find_csv_files(directory, recursive)
    root = Path(directory)

    rows = []
    for i, path in enumerate(files, 1):
        name = str(path.relative_to(root))
        row = {"file": name, "status": "error", "n_signatures": 0,
               "A_hz": None, "B_hz": None, "mean_dbv": None, "error": ""}
        try:
            res = analyze_file(path, cfg)
            row["n_signatures"] = len(res.sigs)
            if res.detected:
                best = res.sigs.iloc[0]
                row.update(status="detected", A_hz=best["A_hz"],
                           B_hz=best["B_hz"], mean_dbv=best["mean_dbv"])
            else:
                row["status"] = "not_detected"
        except Exception as exc:  # noqa: BLE001 - keep the batch going
            row["error"] = f"{type(exc).__name__}: {exc}"
        rows.append(row)

        if verbose:
            extra = f" ({row['n_signatures']} sig)" if row["status"] == "detected" else \
                    f" ({row['error']})" if row["error"] else ""
            print(f"[{i}/{len(files)}] {name}: {row['status']}{extra}")

    return pd.DataFrame(rows, columns=["file", "status", "n_signatures",
                                       "A_hz", "B_hz", "mean_dbv", "error"])


def summarize(summary: pd.DataFrame) -> dict:
    """Detection statistics. Errors are excluded from the analysed count."""
    total = len(summary)
    errors = int((summary["status"] == "error").sum())
    analysed = total - errors
    detected = int((summary["status"] == "detected").sum())
    return {
        "total": total,
        "analysed": analysed,
        "errors": errors,
        "detected": detected,
        "pct_detected": 100 * detected / analysed if analysed else float("nan"),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("directory", help="directory containing scope CSV files")
    ap.add_argument("--recursive", action="store_true", help="also scan subdirectories")
    ap.add_argument("--report", default=None, help="write per-file summary to this CSV")
    ap.add_argument("--quiet", action="store_true", help="suppress per-file progress lines")
    add_analysis_args(ap)
    args = ap.parse_args(argv)

    # Per-file warnings (e.g. jitter) would flood a batch run; show errors only.
    logging.basicConfig(level=logging.ERROR, format="%(levelname)s: %(message)s")

    cfg = config_from_args(args)
    summary = analyze_directory(args.directory, cfg, args.recursive,
                                verbose=not args.quiet)
    if summary.empty:
        print(f"No CSV files found in {args.directory}")
        return

    s = summarize(summary)
    print("\n" + "=" * 60)
    print(f"Files found     : {s['total']}")
    print(f"Analysed OK     : {s['analysed']}")
    if s["errors"]:
        print(f"Failed to read  : {s['errors']}")
    print(f"Signature found : {s['detected']}")
    if s["analysed"]:
        print(f"Detection rate  : {s['pct_detected']:.1f}% "
              f"({s['detected']}/{s['analysed']} analysed files)")
    else:
        print("Detection rate  : n/a (no file could be analysed)")

    if args.report:
        summary.to_csv(args.report, index=False)
        print(f"\nPer-file summary written to {args.report}")


if __name__ == "__main__":
    main()
