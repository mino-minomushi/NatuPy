"""Regression cases for motion import, interpolation and state preservation."""
import csv
import io
import math
import pickle
import sys

import pytest

from natupy import AT_REST, GRAVITY, SwayModel, drive_from_poses
from natupy.__main__ import COLUMNS, main


def model(**kwargs):
    return SwayModel(400, "bra", adult=True, **kwargs)


def samples(bad=False):
    row = list(AT_REST)
    for i in range(9):
        row[1] = math.nan if bad and i == 1 else -GRAVITY + 10 * math.sin(math.pi * i / 10)
        yield row


@pytest.mark.parametrize("mode", [None, "linear", "cubic"])
@pytest.mark.parametrize("fps", [30, 60])
def test_bake_snapshots_each_input_before_advancing_iterator(mode, fps):
    m = model()
    opts = dict(fps=fps, interpolation=mode, output_fps=30)
    expected = m.bake([tuple(d) for d in samples()], **opts)
    assert m.bake(samples(), **opts) == expected
    assert m.bake(samples(), arms=iter([0] * 9), **opts) == expected
    with pytest.raises(ValueError, match="input frame 1"):
        m.bake(samples(bad=True), **opts)


@pytest.mark.parametrize("count", [0, 8, 10])
def test_iterated_arm_length(count):
    with pytest.raises(ValueError, match="one arm"):
        model().bake(samples(), 30, arms=iter([0] * count))


def test_midpoint_failure_identifies_input_interval():
    with pytest.raises(ValueError, match="calculation frame 3 .*input frames 1-2"):
        model().bake([AT_REST, AT_REST, (1e85, *AT_REST[1:])], 30, interpolation="linear")


def yaw(degrees):
    a = math.radians(degrees)
    c, s = math.cos(a), math.sin(a)
    return ((c, 0, s), (0, 1, 0), (-s, 0, c))


@pytest.mark.parametrize("start", [0, 60, 119])
def test_half_turn_independent_of_start(start):
    p = [(0, 0, 0)] * 3
    a, b, c = (yaw(start + angle) for angle in (0, 90, 180))
    with pytest.raises(ValueError, match="180.*0.*1"):
        drive_from_poses(p, [a, c, c], 30)
    with pytest.raises(ValueError, match="180.*2.*0"):
        drive_from_poses(p, [a, b, c], 30, loop=True)
    for angle in (179.9, -179.9):
        end = yaw(start + angle)
        assert drive_from_poses(p, [a, end, end], 30)[0][4] == pytest.approx(30 * math.radians(angle))


def test_unreal_axis_conversion_preserves_unit_directions():
    def axis(x, y, z):
        return -y, z, x

    position = tuple(x / 100 for x in axis(0, 0, 120))
    rotation = tuple(zip(axis(0, -1, 0), axis(0, 0, 1), axis(1, 0, 0)))
    assert position == (0, 1.2, 0)
    assert tuple(drive_from_poses([position] * 3, [rotation] * 3, 30)[0]) == AT_REST


@pytest.mark.parametrize("bad", [True, 0, -1, 2.5, None])
def test_substep_budget_is_positive_integer(bad):
    with pytest.raises(ValueError, match="max_substeps"):
        model(max_substeps=bad)


def test_bad_interval_cannot_consume_frame_or_start_integrating(monkeypatch):
    m = model()
    m.step(1 / 30, AT_REST, frame_index=0)
    with monkeypatch.context() as patch:
        patch.setattr(SwayModel, "_advance", lambda *args: pytest.fail("started to integrate"))
        for dt in (2.001, 33333.3, 1e308):
            with pytest.raises(ValueError, match="max_substeps"):
                m.step(dt, AT_REST, frame_index=1)
        with pytest.raises(ValueError, match="max_substeps"):
            m.bake([AT_REST] * 2, 1e-7)
    m.step(1 / 30, AT_REST, frame_index=1)
    short = model(max_substeps=1)
    short.step(0.002, AT_REST)
    with pytest.raises(ValueError, match="max_substeps"):
        short.step(0.004, AT_REST)
    model(max_substeps=2).step(0.004, AT_REST)


def test_legacy_state_and_current_counter_round_trip():
    m = model(max_substeps=20)
    m.step(1 / 30, AT_REST)
    current = pickle.loads(pickle.dumps(m))
    assert current.max_substeps == 20
    del m._next_frame, m.max_substeps
    old = pickle.loads(pickle.dumps(m))
    assert old.max_substeps == 1000
    for i, d in enumerate(samples()):
        assert current.step(1 / 30, d, frame_index=i + 1) == old.step(1 / 30, d, frame_index=i)


def run_csv(source, dest):
    main([str(source), "--volume", "400", "--adult", "-o", str(dest)])


@pytest.mark.parametrize("bad", ["t", "fy", "p", "extra", "short", "unterminated", "unit"])
def test_malformed_csv_leaves_previous_output_untouched(bad, tmp_path, capsys):
    source, out = tmp_path / "input.csv", tmp_path / "out.csv"
    out.write_bytes(b"previous")
    with source.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS + ([bad] if bad in COLUMNS else []))
        for i in range(2):
            t = i * (33333 if bad == "unit" else 1 / 30)
            row = [t, *AT_REST, 0]
            if bad in COLUMNS:
                row.append(t)
            elif i and bad == "extra":
                row.append(1)
            elif i and bad == "short":
                row.pop()
            writer.writerow(row)
        if bad == "unterminated":
            f.write('"broken')
    with pytest.raises(SystemExit) as exc:
        run_csv(source, out)
    message = capsys.readouterr().err
    assert exc.value.code == 2 and "natupy:" in message
    if bad == "unit":
        assert "frames 0-1" in message and "max_substeps" in message
    assert out.read_bytes() == b"previous"


def test_bom_reordered_csv_with_named_metadata_and_output_errors(tmp_path, monkeypatch, capsys):
    src, out = tmp_path / "input.csv", tmp_path / "out.csv"
    buf = io.StringIO()
    writer = csv.writer(buf, quoting=csv.QUOTE_ALL)
    writer.writerow([*reversed(COLUMNS), "tag"])
    for t in (0, 1 / 30):
        writer.writerow([*reversed([t, *AT_REST, 0]), "a"])
    raw = "\ufeff" + buf.getvalue()
    monkeypatch.setattr(sys, "stdin", io.StringIO(raw))
    run_csv("-", out)
    assert len(out.read_text().splitlines()) == 3
    src.write_bytes(raw.encode())
    for dest in (src, tmp_path / "missing" / "output.csv"):
        with pytest.raises(SystemExit) as exc:
            run_csv(src, dest)
        assert exc.value.code == 2 and "Traceback" not in capsys.readouterr().err
        assert src.read_bytes() == raw.encode()
