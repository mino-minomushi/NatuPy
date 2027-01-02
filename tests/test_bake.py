"""Offline baking at different input, calculation and output rates."""
import math

import pytest

from motion import synthetic
from natupy import AT_REST, SwayModel


def model(side="L"):
    return SwayModel(400, "bra", adult=True, side=side)


@pytest.mark.parametrize("fps", [30, 60, 90, 120])
@pytest.mark.parametrize("n", [1, 10, 11])
def test_output_at_30_keeps_all_source_updates(fps, n):
    drives, arms = zip(*(synthetic(0.4 + i / fps) for i in range(n)))
    m, live = model("R"), model("R")
    for obj in (m, live):
        obj.tune(softness=1.4, damping=0.6)
    full = [live.step(1 / fps, d, p) for d, p in zip(drives, arms)]
    actual = m.bake(iter(drives), fps, arms=iter(arms), output_fps=30)
    assert actual == full[::fps // 30]


@pytest.mark.parametrize("mode", [None, "linear", "cubic"])
def test_baking_is_repeatable_and_does_not_consume_live_frames(mode):
    m, other = model(), model()
    for obj in (m, other):
        obj.step(1 / 30, *synthetic(0.3), frame_index=0)
    drives = [synthetic(i / 30)[0] for i in range(9)]
    first = m.bake(drives, 30, interpolation=mode)
    assert first == model().bake(drives, 30, interpolation=mode)
    assert m.step(1 / 30, *synthetic(0.4), frame_index=1) == other.step(1 / 30, *synthetic(0.4), frame_index=1)


@pytest.mark.parametrize("mode", ["linear", "cubic"])
def test_midpoints_and_clipped_arm_match_manual_sixty_hz_steps(mode):
    xs, arms = (0, 4, 4, 0), [-1, 1, 1, -1]
    drives = [(x, *AT_REST[1:]) for x in xs]
    expected_x = [0, 2, 4, 4.5 if mode == "cubic" else 4, 4, 2, 0]
    live = model()
    expected = [live.step(1 / 60, (x, *AT_REST[1:]), p)
                for x, p in zip(expected_x, [-1, 0, 1, 1, 1, 0, -1])]
    m = model()
    assert m.bake(drives, 30, arms=arms, output_fps=60, interpolation=mode) == expected
    assert m.bake(drives, 30, arms=arms, interpolation=mode) == expected[::2]
    assert m.bake([], 30, interpolation=mode) == []
    assert len(m.bake(drives[:1], 30, output_fps=60, interpolation=mode)) == 1


@pytest.mark.parametrize("kwargs", [dict(fps=0), dict(fps=math.nan), dict(fps=60, output_fps=24),
                                    dict(fps=30, output_fps=60), dict(fps=30, output_fps=math.inf),
                                    dict(fps=30, interpolation="bad"), dict(fps=30, arms=[0])])
def test_reject_incompatible_rates_or_lengths(kwargs):
    with pytest.raises(ValueError):
        model().bake([AT_REST] * 2, **kwargs)


def test_bad_original_arm_is_never_clipped():
    with pytest.raises(ValueError, match="input frame 2"):
        model().bake([AT_REST] * 4, 30, arms=[0, 0, 1.1, 0], interpolation="cubic")


def test_offline_example_runs(capsys):
    import runpy
    from pathlib import Path

    runpy.run_path(str(Path(__file__).resolve().parents[1] / "examples/bake_30fps.py"), run_name="__main__")
    text = capsys.readouterr().out
    assert "60 to 30: 121 frames" in text and "30 to 60: 241 frames" in text
