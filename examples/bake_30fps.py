"""Offline example. Keep native poses until differentiation, then choose the output rate."""
import math

from natupy import AT_REST, SwayModel, drive_from_poses


def make_drives(fps):
    # Four seconds with both endpoints included.
    positions = [(0, 1.15 + 0.025 * math.cos(2 * math.pi * 3 * i / fps), 0)
                 for i in range(4 * fps + 1)]
    identity = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    return drive_from_poses(positions, [identity] * len(positions), fps)


def bake_with_lead(model, drives, arms, fps, output_fps):
    """For 30 or 60 Hz clips that start in motion and have no earlier samples."""
    if len(drives) != len(arms):
        raise ValueError("Supply one arm value per drive")
    lead = round(1.5 * fps)
    padded = [AT_REST] * lead
    swing = [0.0] * lead
    for i, (drive, arm) in enumerate(zip(drives, arms)):
        t = min(1.0, i / (0.2 * fps))
        w = t * t * (3 - 2 * t)
        padded.append([a + w * (b - a) for a, b in zip(AT_REST, drive)])
        swing.append(w * arm)
    result = model.bake(padded, fps, arms=swing, output_fps=output_fps)
    return result[round(1.5 * output_fps):]


if __name__ == "__main__":
    model = SwayModel(400, "bra", adult=True)
    # Use all available 60 Hz samples. Keep every second computed displacement.
    from_60 = model.bake(make_drives(60), fps=60, output_fps=30)

    # For an original 30 Hz clip, compare native processing with optional drive interpolation.
    drives = make_drives(30)
    native = model.bake(drives, fps=30)
    cubic = model.bake(drives, fps=30, interpolation="cubic")
    # If playback needs intermediate frames, calculate them from the drive instead of repeating positions.
    at_60 = model.bake(drives, fps=30, interpolation="linear", output_fps=60)
    lead = bake_with_lead(model, drives, [0.0] * len(drives), 30, 30)
    assert len(lead) == len(native)
    for name, frames in [("60 to 30", from_60), ("30 native", native), ("30 with lead", lead),
                         ("30 cubic", cubic), ("30 to 60", at_60)]:
        tip = [1000 * f["N3"][1] for f in frames[len(frames) // 2:]]
        print(f"{name}: {len(frames)} frames, N3 vertical range {max(tip) - min(tip):.3f} mm")
