"""Check pose conversion independently of the fitted physics coefficients."""
import math
import runpy
from pathlib import Path

import pytest

from natupy import GRAVITY, arm_swing, drive_from_poses

IDENTITY = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
HALF_TURN = ((-1, 0, 0), (0, 1, 0), (0, 0, -1))
ORIGIN = (0, 0, 0)


@pytest.mark.parametrize("fps", [30, 60])
@pytest.mark.parametrize("count", [3, 4, 12, 120])
def test_nonloop_constant_acceleration_including_both_ends(fps, count):
    times = [i / fps for i in range(count)]
    positions = [(t * t / 2, 1 + 0.1 * t - t * t, 3 * t) for t in times]
    drives = drive_from_poses(positions, [IDENTITY] * count, fps)
    assert len(drives) == count
    for row in drives:
        assert row == pytest.approx([-1, 2 - GRAVITY, 0] + [0] * 6, abs=1e-10)


def test_nonloop_accelerations_satisfy_spline_equations():
    y = [0, 0.01, -0.005, 0.024, 0.012, 0.019]
    drives = drive_from_poses([(x, 0, 0) for x in y], [IDENTITY] * len(y), 30)
    a = [-row[0] for row in drives]
    assert a[0] == a[1] and a[-1] == a[-2]
    for i in range(1, len(y) - 1):
        assert a[i - 1] + 4 * a[i] + a[i + 1] == pytest.approx(
            6 * 30**2 * (y[i + 1] - 2 * y[i] + y[i - 1]))


@pytest.mark.parametrize("bad", [None, math.nan, math.inf, -math.inf])
def test_missing_arm_angle_is_not_full_swing(bad):
    for pair in [(bad, 0), (0, bad)]:
        with pytest.raises(ValueError, match="finite"):
            arm_swing(*pair)


@pytest.mark.parametrize("bad", [None, math.nan, math.inf, -math.inf, 0, -1, 1e-200, 1e200])
def test_invalid_fps(bad):
    with pytest.raises(ValueError, match="fps"):
        drive_from_poses([ORIGIN] * 3, [IDENTITY] * 3, bad)


@pytest.mark.parametrize("loop", [False, True])
def test_identifies_bad_frame_before_differentiating(loop):
    for p in [(0, math.nan, 0), (0, 0), (0, 0, 0, 0), None]:
        with pytest.raises(ValueError, match="position.*frame 1"):
            drive_from_poses([ORIGIN, p, ORIGIN], [IDENTITY] * 3, 60, loop)
    for r in [IDENTITY[:2], [*IDENTITY[:2], (0, 0, math.inf)], (0, 0, 0), None]:
        with pytest.raises(ValueError, match="rotation.*frame 2"):
            drive_from_poses([ORIGIN] * 3, [IDENTITY, IDENTITY, r], 60, loop)


def test_ambiguous_half_turn_identifies_the_pair_even_across_loop_seam():
    quarter = ((0, 0, 1), (0, 1, 0), (-1, 0, 0))
    with pytest.raises(ValueError, match="180.*0.*1"):
        drive_from_poses([ORIGIN] * 3, [IDENTITY, HALF_TURN, quarter], 30)
    rotations = [IDENTITY, quarter, HALF_TURN]
    with pytest.raises(ValueError, match="180.*2.*0"):
        drive_from_poses([ORIGIN] * 3, rotations, 30, loop=True)
    for d in drive_from_poses([ORIGIN] * 3, rotations, 30):
        assert d[4] == pytest.approx(15 * math.pi)


@pytest.mark.parametrize("fps", [30, 60])
def test_loop_derivatives_include_closing_interval(fps):
    # Three samples around a circle: rotation advances by 120 degrees at every step.
    rotations = []
    for a in (0, 2 * math.pi / 3, 4 * math.pi / 3):
        c, s = math.cos(a), math.sin(a)
        rotations.append(((c, 0, s), (0, 1, 0), (-s, 0, c)))
    d = drive_from_poses([ORIGIN] * 3, rotations, fps, loop=True)
    assert len(d) == 3
    for row in d:
        assert row == pytest.approx([0, -GRAVITY, 0, 0, 2 * math.pi * fps / 3, 0, 0, 0, 0], abs=1e-10)


def test_character_example_does_not_silently_drop_bone_samples():
    example = runpy.run_path(str(Path(__file__).resolve().parents[1] / "examples" / "character.py"))
    with pytest.raises(ValueError, match="same number"):
        example["thorax_from_bone"]([ORIGIN] * 4, [IDENTITY] * 3, ORIGIN, IDENTITY, ORIGIN, ORIGIN)
