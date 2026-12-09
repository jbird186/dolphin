#!/usr/bin/env python3
"""Stream CSV waveform data into scope_signature.ino (built with #define INJECT_SERIAL 1).

Examples:
  # scope export with two header rows (second,Volt): rate comes from the time column
  python inject_csv.py scope_12.csv --port /dev/ttyUSB0 --column Volt --time-column second --all-windows

  # one-column CSV of volts, known sample rate, first 2048 samples
  python inject_csv.py cap.csv --port COM5 --fs 500000

  # two-column CSV (time in us, ADC counts), every 2048-sample window of the file,
  # with a parameter override
  python inject_csv.py cap.csv --port /dev/ttyUSB0 --column adc --time-column t \\
      --time-unit us --units counts --all-windows --set prominence_db=8

  # no hardware: write the frames to a file instead
  python inject_csv.py cap.csv --fs 500000 --out frames.bin

Requires: pip install pyserial   (only when sending to a port)
"""
import argparse, csv, math, statistics, struct, sys, time

MAGIC = b"SIG1"
PARAMS = ["prominence_db", "tol_bins", "top_n", "strong_n", "min_strong", "b_max_hz"]
TIME_UNITS = {"s": 1.0, "ms": 1e-3, "us": 1e-6, "ns": 1e-9}


def is_number(x):
    try:
        float(x)
        return True
    except ValueError:
        return False


def load_csv(path, column, time_column):
    with open(path, newline="") as f:
        rows = [r for r in csv.reader(f) if any(c.strip() for c in r)]
    if not rows:
        sys.exit(f"{path}: empty file")
    # Leading non-numeric rows are headers (scope exports often have two, e.g.
    # "x-axis,1" / "second,Volt"); a column can be named by any of their cells.
    i = 0
    while i < len(rows) and not all(is_number(c) for c in rows[i] if c.strip()):
        i += 1
    headers, rows = [[c.strip() for c in r] for r in rows[:i]], rows[i:]
    if not rows:
        sys.exit(f"{path}: no numeric data rows")
    ncols = len(rows[0])
    names = [" / ".join(h[c] for h in headers if c < len(h) and h[c]) or str(c) for c in range(ncols)]

    def resolve(spec):
        for h in headers:
            if spec in h:
                return h.index(spec)
        if spec.lstrip("-").isdigit() and -ncols <= int(spec) < ncols:
            return int(spec)
        sys.exit(f"{path}: column '{spec}' not found (columns: {names})")

    if column is None:
        if ncols != 1:
            sys.exit(f"{path}: {ncols} columns; pick one with --column (columns: {names})")
        ci = 0
    else:
        ci = resolve(column)
    ti = resolve(time_column) if time_column is not None else None

    try:
        values = [float(r[ci]) for r in rows]
        times = [float(r[ti]) for r in rows] if ti is not None else None
    except (ValueError, IndexError) as e:
        sys.exit(f"{path}: bad row ({e})")
    return values, times


def sample_rate(times, unit):
    dts = [b - a for a, b in zip(times, times[1:])]
    dt = statistics.median(dts)
    if dt <= 0:
        sys.exit("time column is not increasing")
    if max(abs(d - dt) for d in dts) > 0.01 * dt:
        print("warning: time column is not uniformly spaced (>1%); using the median step", file=sys.stderr)
    return 1.0 / (dt * TIME_UNITS[unit])


def make_frame(samples, fs, overrides):
    p = [overrides.get(k, float("nan")) for k in PARAMS]
    n = len(samples)
    return MAGIC + struct.pack("<If6f", n, fs, *p) + struct.pack(f"<{n}f", *samples)


def wait_for(ser, token, timeout):
    """Read lines until one starts with token; returns (found, lines before it)."""
    end, seen = time.time() + timeout, []
    while time.time() < end:
        line = ser.readline().decode(errors="replace").strip()
        if line.startswith(token):
            return True, seen
        if line:
            seen.append(line)
    return False, seen


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--port", help="serial port; omit when using --out")
    ap.add_argument("--baud", type=int, default=115200, help="must match SERIAL_BAUD in the sketch")
    ap.add_argument("--out", help="write frames to this file instead of a serial port")
    ap.add_argument("--column", help="value column (name or index); optional for single-column files")
    ap.add_argument("--time-column", help="time column (name or index); used to derive the sample rate")
    ap.add_argument("--time-unit", choices=TIME_UNITS, default="s")
    ap.add_argument("--fs", type=float, help="sample rate in Hz (overrides the time column)")
    ap.add_argument("--units", choices=["volts", "counts"], default="volts",
                    help="'counts' = raw 12-bit ADC values, scaled like the sketch")
    ap.add_argument("--full-scale", type=float, default=3.3, help="volts at 4095 counts (match ADC_FULL_SCALE_V)")
    ap.add_argument("-n", type=int, default=2048, help="samples per window; power of two <= N_SAMPLES")
    ap.add_argument("--offset", type=int, default=0, help="first sample of the first window")
    ap.add_argument("--all-windows", action="store_true", help="analyse every full window in the file")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="override a parameter: " + ", ".join(PARAMS))
    a = ap.parse_args()

    if a.n < 4 or a.n & (a.n - 1):
        sys.exit("-n must be a power of two")
    if not a.port and not a.out:
        sys.exit("give --port or --out")
    overrides = {}
    for item in a.set:
        k, _, v = item.partition("=")
        if k not in PARAMS or not is_number(v):
            sys.exit(f"bad --set '{item}' (names: {', '.join(PARAMS)})")
        overrides[k] = float(v)

    ser = outfile = None
    if a.out:
        outfile = open(a.out, "wb")
    else:
        import serial  # pip install pyserial
        ser = serial.Serial(a.port, a.baud, timeout=0.2)
        ready, _ = wait_for(ser, "READY", 8)  # opening the port usually resets the board
        if not ready:
            print("warning: no READY from the board; is it built with INJECT_SERIAL 1?", file=sys.stderr)

    for path in a.csv:
        values, times = load_csv(path, a.column, a.time_column)
        fs = a.fs or (sample_rate(times, a.time_unit) if times else None)
        if not fs:
            sys.exit(f"{path}: need --fs or --time-column")
        if a.units == "counts":
            values = [v * a.full_scale / 4095.0 for v in values]

        n = a.n
        avail = len(values) - a.offset
        if avail < n:
            n = 1 << (avail.bit_length() - 1) if avail >= 4 else 0
            if not n:
                sys.exit(f"{path}: not enough samples after offset {a.offset}")
            print(f"{path}: only {avail} samples available, using n={n}", file=sys.stderr)
        starts = range(a.offset, len(values) - n + 1, n) if a.all_windows else [a.offset]

        for w, start in enumerate(starts):
            label = f"{path} [{start}:{start + n}] fs={fs:.0f} Hz"
            frame = make_frame(values[start:start + n], fs, overrides)
            if outfile:
                outfile.write(frame)
                print(f"{label}: wrote {len(frame)} bytes")
                continue
            if w:  # the first READY was consumed at startup
                wait_for(ser, "READY", 5)
            print(f"== {label}")
            ser.write(frame)
            ser.flush()
            done, lines = wait_for(ser, "DONE", 15)
            print("\n".join(lines) if lines else "(no output)")
            if not done:
                print("warning: timed out waiting for DONE", file=sys.stderr)


if __name__ == "__main__":
    main()
