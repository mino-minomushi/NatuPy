"""Check continuity without guessing which independent models belong together."""
import csv
from pathlib import Path

import pytest

from natupy import AT_REST, SwayModel
from motion import synthetic


def create(side="L"):
    return SwayModel(400, "bra", adult=True, side=side)


@pytest.mark.parametrize("fps", [30, 60])
def test_recreating_or_resetting_each_frame_stops_at_second_sample(fps):
    dt = 1 / fps
    model = create()
    model.step(dt, *synthetic(0), frame_index=0)
    model.reset()
    for restarted in (model, create()):
        with pytest.raises(ValueError, match="expected 0.*reuse"):
            restarted.step(dt, *synthetic(dt), frame_index=1)
        assert restarted.step(dt, *synthetic(0), frame_index=0) == create().step(dt, *synthetic(0))


def test_rejected_frames_do_not_change_state_or_consume_the_index():
    model, reference = create(), create()
    dt = 1 / 30
    for m in (model, reference):
        m.step(dt, AT_REST, frame_index=0)
    for bad in [0, 2, -1, True, 1.0, "1"]:
        with pytest.raises(ValueError, match="frame_index"):
            model.step(dt, *synthetic(dt), frame_index=bad)
    with pytest.raises(ValueError):
        model.step(dt, AT_REST, arm=2, frame_index=1)
    for i in (1, 2):
        drive, arm = synthetic(i * dt)
        assert model.step(dt, drive, arm, frame_index=i) == reference.step(dt, drive, arm)


def test_counts_are_per_instance_and_include_unnumbered_steps():
    left, other, right = create(), create(), create("R")
    dt = 1 / 60
    left.step(dt, AT_REST)
    left.tune(softness=1.3)
    left.step(dt, AT_REST, frame_index=1)
    for m in (other, right):
        m.step(dt, AT_REST, frame_index=0)
    left.reset()
    left.step(dt, AT_REST, frame_index=0)
    for m in (other, right):
        m.step(dt, AT_REST, frame_index=1)


def test_four_laps_match_the_400_ml_bra_reference():
    # Same startup blend and final lap as validation/validate.py.
    path = Path(__file__).resolve().parents[1] / "validation" / "run_unseen.csv"
    with path.open(newline="") as f:
        rows = csv.reader(f)
        next(rows)
        frames = [list(map(float, row[1:])) for row in rows]
    model, reference = create(), create()
    dt = (2 / 3) / len(frames)
    rest = [*AT_REST, 0.0]
    tip = []
    for i in range(4 * len(frames)):
        u = min(1.0, 2 * i / len(frames))
        u = u * u * (3 - 2 * u)
        *drive, arm = [a + (b - a) * u for a, b in zip(rest, frames[i % len(frames)])]
        moved = model.step(dt, drive, arm, frame_index=i)
        assert moved == reference.step(dt, drive, arm)
        if i >= 3 * len(frames):
            tip.append(1000 * moved["N3"][1])
    assert max(tip) - min(tip) == pytest.approx(33.307, abs=0.001)
