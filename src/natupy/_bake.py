"""Offline sampling of an evenly spaced drive sequence. Standard library only."""
import math
from copy import copy
from itertools import zip_longest


def _rate(value):
    try:
        fps = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("fps must be a finite positive number") from exc
    if isinstance(value, bool) or not 0 < fps < math.inf or not math.isfinite(1 / fps):
        raise ValueError("fps must be a finite positive number")
    return fps


def _samples(rows, interpolation):
    for i, a in enumerate(rows):
        yield a
        if interpolation is None or i + 1 == len(rows):
            continue
        b = rows[i + 1]
        if interpolation == "cubic" and 0 < i < len(rows) - 2:
            # Four-point midpoint. Only the interpolated arm can overshoot its legal range.
            mid = [(x + y) / 2 + ((x - u) + (y - v)) / 16 for u, x, y, v in zip(rows[i - 1], a, b, rows[i + 2])]
            mid[-1] = max(-1.0, min(1.0, mid[-1]))
        else:
            mid = [(x + y) / 2 for x, y in zip(a, b)]
        yield mid


def bake(model, drives, fps, arms, output_fps, interpolation):
    if interpolation not in (None, "linear", "cubic"):
        raise ValueError("interpolation must be None, 'linear' or 'cubic'")
    fps = _rate(fps)
    rate = _rate(fps * 2) if interpolation else fps
    target = fps if output_fps is None else _rate(output_fps)
    ratio = rate / target
    if not math.isfinite(ratio) or ratio < 1 or not math.isclose(ratio, round(ratio), rel_tol=1e-12):
        raise ValueError("output_fps must divide the calculation rate (fps, or 2*fps with interpolation)")
    stride = round(ratio)
    dt = 1 / rate
    model._check_interval(dt)
    # Consume each pair before requesting the next one. A reader may yield the same
    # mutable buffer repeatedly, with different values at each iteration.
    missing = object()
    pairs = (((drive, 0.0) for drive in drives) if arms is None
             else zip_longest(drives, arms, fillvalue=missing))
    rows = []
    for i, (drive, arm) in enumerate(pairs):
        if drive is missing or arm is missing:
            raise ValueError(f"input frame {i}: expected one arm sample per frame")
        try:
            d, p = model._sample(drive, arm)
        except ValueError as exc:
            raise ValueError(f"input frame {i}: {exc}") from exc
        rows.append([*d, p])

    # A bake is a separate clip. Leave any live step() history and frame count alone.
    work = copy(model)
    work.reset()
    result = []
    for i, row in enumerate(_samples(rows, interpolation)):
        try:
            moved = work.step(dt, row[:9], row[9], frame_index=i)
        except ValueError as exc:
            if interpolation is None:
                raise
            j = i // 2
            source = f"input frames {j}-{j + 1}" if i % 2 else f"input frame {j}"
            raise ValueError(f"calculation frame {i} ({source}): {exc}") from exc
        if i % stride == 0:
            result.append(moved)
    return result
