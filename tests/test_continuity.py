"""A rejected frame must be retryable without changing earlier motion."""
import csv
import math

import pytest

from motion import synthetic
from natupy import AT_REST, SwayModel, drive_from_poses
from natupy.__main__ import COLUMNS, main

I = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


@pytest.mark.parametrize("volume,condition", [(400, "bra"), (743.54, "none"), (100, "sports")])
@pytest.mark.parametrize("side", ["L", "R"])
def test_numerical_failure_preserves_motion_and_tuning(volume, condition, side):
    a, b = [SwayModel(volume, condition, adult=True, side=side) for _ in range(2)]
    for i in range(10):
        dt = 1 / (30 if i % 2 == 0 else 60)
        if i == 4:
            for m in (a, b):
                m.tune(softness=1.25, damping=0.7)
            # The drive is finite but its integration overflows after earlier substeps.
            with pytest.raises(ValueError, match="frame 4"):
                a.step(dt, [*AT_REST[:3], 1e60, 0, 0, 0, 0, 0], frame_index=i)
            if condition == "bra":
                # Failure later in the 400 mL readout, after integration.
                with pytest.raises(ValueError, match="frame 4"):
                    a.step(dt, [1e85, *AT_REST[1:]], frame_index=i)
        drive, arm = synthetic(0.3 + i / 40)
        assert a.step(dt, drive, arm, frame_index=i) == b.step(dt, drive, arm)


def test_failed_first_readout_can_restart_at_zero():
    a, b = [SwayModel(400, "bra", adult=True) for _ in range(2)]
    with pytest.raises(ValueError, match="frame 0"):
        a.step(1 / 60, [1e85, *AT_REST[1:]], frame_index=0)
    for i in range(3):
        assert a.step(1 / 60, AT_REST, frame_index=i) == b.step(1 / 60, AT_REST)


@pytest.mark.parametrize("bad", [(None, AT_REST), (1 / 30, None), (1 / 30, AT_REST, None),
                                  (1 / 30, [10**400, *AT_REST[1:]]), (1 / 30, AT_REST, math.nan)])
def test_bad_step_values_are_retryable(bad):
    model = SwayModel(400, "bra", adult=True)
    with pytest.raises(ValueError):
        model.step(*bad, frame_index=0)
    model.step(1 / 30, AT_REST, frame_index=0)


@pytest.mark.parametrize("bad", [((2, 0, 0), (0, 2, 0), (0, 0, 2)),
                                 ((1, 0, 0), (0, 1, 0), (0, 0, -1)),
                                 ((1, 0, 0), (0.1, 1, 0), (0, 0, 1))])
def test_invalid_rotation_identifies_frame(bad):
    with pytest.raises(ValueError, match="rotation.*frame 1"):
        drive_from_poses([(0, 0, 0)] * 3, [I, bad, I], 60)


def test_rounded_rotation_is_still_usable():
    r = ((0.707, 0, 0.707), (0, 1, 0), (-0.707, 0, 0.707))
    for row in drive_from_poses([(0, 0, 0)] * 3, [r] * 3, 60):
        assert row == pytest.approx(AT_REST)


@pytest.mark.parametrize("bad", [None, (0, 1), (0, 1, 2, 3), (0, math.nan, 1)])
def test_positions_requires_complete_points(bad):
    model = SwayModel(400, "bra", adult=True)
    moved = model.step(1 / 60, AT_REST)
    assert model.positions(moved)["N3"] == pytest.approx(model.rest["N3"])
    if bad is None:
        del moved["N3"]
    else:
        moved["N3"] = bad
    with pytest.raises(ValueError, match="N3"):
        model.positions(moved)


def test_csv_preserves_time_and_reports_broken_sequence(tmp_path, capsys):
    source, output = tmp_path / "in.csv", tmp_path / "out.csv"
    args = [str(source), "--volume", "400", "--adult", "-o", str(output)]
    times = [1700000000 + i / 30 for i in range(4)]
    with source.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        for t in times:
            writer.writerow([t, *AT_REST, 0])
    main(args)
    with output.open(newline="") as f:
        assert [float(row["t"]) for row in csv.DictReader(f)] == times
    previous = output.read_bytes()
    with source.open("a", newline="") as f:
        csv.writer(f).writerow([times[-1], *AT_REST, 0])
    with pytest.raises(SystemExit) as exc:
        main(args)
    assert exc.value.code == 2
    assert "frame 4" in capsys.readouterr().err
    assert output.read_bytes() == previous


def test_nonfinite_derived_acceleration_stops_at_pose_conversion():
    with pytest.raises(ValueError, match="non-finite drive"):
        drive_from_poses([(0, 0, 0), (1e308, 0, 0), (0, 0, 0)], [I] * 3, 30)


@pytest.mark.parametrize("t", ["0", "-0.1", "nan", "inf", "bad"])
def test_csv_invalid_time_points_to_first_bad_frame(tmp_path, capsys, t):
    source = tmp_path / "in.csv"
    with source.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerow([0, *AT_REST, 0])
        writer.writerow([t, *AT_REST, 0])
    with pytest.raises(SystemExit) as exc:
        main([str(source), "--adult", "--volume", "400"])
    captured = capsys.readouterr()
    assert exc.value.code == 2 and "frame 1" in captured.err
    assert not captured.out
