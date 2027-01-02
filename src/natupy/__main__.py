"""Command line: CSV of thorax input -> CSV of displacements in millimetres. No display needed."""
import argparse
import csv
import math
import os
import sys
from contextlib import nullcontext
from itertools import chain

from .model import CONDITIONS, DEFAULT_MAX_SUBSTEPS, POINTS, VOLUMES_ML, SwayModel

COLUMNS = "t,fx,fy,fz,wx,wy,wz,ax,ay,az,p".split(",")


def _read_input(f):
    first = next(f, "").removeprefix("\ufeff")
    reader = csv.reader(chain([first], f), strict=True)
    header = next(reader, [])
    for key in COLUMNS:
        if header.count(key) != 1:
            raise ValueError(f"expected exactly one column named {key!r}")
    columns = [header.index(k) for k in COLUMNS]
    data = []
    for row in reader:
        if not row:
            continue
        i = len(data)
        if len(row) != len(header):
            raise ValueError(f"frame {i}: expected {len(header)} columns, got {len(row)}")
        try:
            values = [float(row[j]) for j in columns]
        except ValueError as exc:
            raise ValueError(f"frame {i}: expected numeric values in all input columns") from exc
        t = values[0]
        if not math.isfinite(t) or (i and t <= data[-1][0]):
            raise ValueError(f"frame {i}: t must be finite and strictly increasing in seconds")
        data.append(values)
    if len(data) < 2:
        raise ValueError("the input needs at least two rows")
    return data


def main(argv=None):
    ap = argparse.ArgumentParser(prog="natupy", description=__doc__)
    ap.add_argument("input", help="CSV with the header " + ",".join(COLUMNS) + " (use - for stdin)")
    ap.add_argument("-o", "--output", default="-", help="output CSV (default: stdout)")
    ap.add_argument("--volume", type=float, required=True, help="mL of one breast (largest 984.55), one of " + ", ".join(f"{v:g}" for v in VOLUMES_ML))
    ap.add_argument("--condition", choices=CONDITIONS, default="none")
    ap.add_argument("--side", choices=("L", "R"), default="L")
    ap.add_argument("--softness", type=float, default=1.0, help="1 (standard) to 2: larger = stronger sway")
    ap.add_argument("--damping", type=float, default=1.0, help="1 (standard) down to 0.25: smaller = longer sway")
    ap.add_argument("--max-substeps", type=int, default=DEFAULT_MAX_SUBSTEPS,
                    help="maximum substeps per interval (default: %(default)s). Times are in seconds")
    ap.add_argument("--adult", action="store_true", help="required: confirms that the body is an adult")
    a = ap.parse_args(argv)
    try:
        model = SwayModel(a.volume, a.condition, adult=a.adult, side=a.side,
                          softness=a.softness, damping=a.damping, max_substeps=a.max_substeps)
        with (nullcontext(sys.stdin) if a.input == "-" else open(a.input, encoding="utf-8-sig", newline="")) as f:
            data = _read_input(f)
        if a.input != "-" and a.output != "-" and os.path.exists(a.output) and os.path.samefile(a.input, a.output):
            raise ValueError("input and output must be different files")
        out = []
        for i, (t, *drive, p) in enumerate(data):
            dt = t - data[i - 1][0] if i else data[1][0] - t
            try:
                moved = model.step(dt, drive, p, frame_index=i)
            except ValueError as exc:
                j = max(0, i - 1)
                raise ValueError(f"frame {i} (time from frames {j}-{j + 1}): {exc}") from exc
            out.append([repr(t)] + [f"{1000 * x:.6f}" for k in POINTS for x in moved[k]])
        with (nullcontext(sys.stdout) if a.output == "-" else open(a.output, "w", encoding="utf-8", newline="")) as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(["t"] + [f"{k}_{x}_mm" for k in POINTS for x in "xyz"])
            w.writerows(out)
    except (ValueError, TypeError, OSError, csv.Error) as e:
        ap.exit(2, f"natupy: {e}\n")


if __name__ == "__main__":
    main()
