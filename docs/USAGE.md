# How to use NatuPy

[日本語](USAGE.ja.md) · [Back to the README](../README.md)

1. [First run](#1-first-run)
2. [Overview](#2-overview)
3. [Choose a size and a condition](#3-choose-a-size-and-a-condition)
4. [Prepare the thorax motion](#4-prepare-the-thorax-motion)
5. [Step through the frames](#5-step-through-the-frames)
6. [Make the sway stronger](#6-make-the-sway-stronger)
7. [Apply it to a character](#7-apply-it-to-a-character)
8. [Command line](#8-command-line)
9. [Troubleshooting](#9-troubleshooting)
10. [Reference](#10-reference)

## 1. First run

Download the repository, then run in its folder:

```bash
pip install .
python examples/bounce.py       # a bounce; prints the motion of both tips
python examples/character.py    # chest bone -> sway -> vertices, the whole path
```

The shortest use:

```python
from natupy import AT_REST, SwayModel

model = SwayModel(400, "bra", adult=True)       # 400 mL per side, bra, left
model.step(1 / 60, AT_REST)                     # first call: start from standing still
moved = model.step(1 / 60, (0, -14, 0, 0, 0, 0, 0, 0, 0))   # accelerating upwards
print(moved["N3"])                              # displacement of the tip (left, up, forward), metres
```

## 2. Overview

```
chest bone motion --> drive_from_poses() --> nine numbers per frame --> model.step() --> 19 displacements --> add to vertices or a bone
(position, rotation)                         + arm swing (one number)
```

- Units are metres, seconds and radians. Divide centimetres by 100 first.
- The result is the **displacement from standing still**, in the frame of the thorax. It does not contain the motion of
  the body itself.
- Left and right are separate. Make one `side="L"` and one `side="R"` and give both the **same input**; the mirroring
  happens inside.

## 3. Choose a size and a condition

**The largest size is 984.55 mL for one breast** (`natupy.MAX_VOLUME_ML`). There are no coefficients above it, and
larger values raise an error.

Only these nine sizes exist. Values in between are rejected, so pick the nearest.

| Volume of one breast (mL) | Conditions | Checked with |
|---|---|---|
| 100 / 200 / 300 | all four | dance |
| **400** | all four | dance, running |
| 534.21 / 635.07 | all four | dance |
| **743.54** | all four | dance, running |
| 859.93 | all four | dance. Parts of the vigorous FEM runs failed the quality check and were left out of the fit |
| **984.55 (largest)** | all four | as above. It is the end of the range: use with the most care |

Conditions are `"none"`, `"bra"`, `"sports"` and `"bikini"`. If in doubt start with `400` or `743.54`, the two sizes
that were compared with FEM in running.

## 4. Prepare the thorax motion

Give `drive_from_poses(positions, rotations, fps, loop)` the **position** and **rotation** of each frame.

### Axes

The world is **right-handed with y up**. On the body, x = left, y = up, z = forward.

| Source | The character faces | Use as (x, y, z) |
|---|---|---|
| glTF / VRM 1.0 / Three.js | +Z | (X, Y, Z), unchanged |
| Blender | −Y | (X, Z, −Y) |
| Unity | +Z | (−X, Y, Z) |
| Unreal Engine | +X | (−Y, Z, X) / 100 (cm to m) |

Turn the character first if it faces another way.

`rotations` are 3x3 matrices. **Column 1 is the direction of the body's left, column 2 up, column 3 forward**, in world
axes. Standing and facing +z gives the identity. Apply only the axis permutation and signs to each column.
For Unreal Engine, **divide only positions by 100**. Keep direction vectors at unit length.

```python
def axis(x, y, z):
    return -y, z, x

position = tuple(v / 100 for v in axis(0, 0, 120))
rotation = tuple(zip(axis(0, -1, 0), axis(0, 0, 1), axis(1, 0, 0)))
```


### If the bone has other axes

The axes of a chest bone rarely match the body's left, up and forward. Passing the bone matrix directly makes the sway
point the wrong way. Use the rotation since the rest pose instead:

```
body rotation(t) = bone rotation(t) x transpose of bone rotation(rest pose)
```

`thorax_from_bone()` in [`examples/character.py`](../examples/character.py) does this and places the origin. Copy it.

### Where the origin goes

On the midline of the body, **so that the standing left tip is at `model.rest["N3"]`**: depending on the case
0 to 2 cm below the height of the tip and 8 to 15 cm behind it. The centre of rotation matters for twisting and bowing, so do not use the root of
the bone as it is.

### Characters of another height

The model body is 1.70 m tall. For another height, divide the positions by `height / 1.70` and multiply the result by the
same number (`size` in `character.py`). This is a rule of thumb that was not checked with FEM.

### Loops and smoothness

- Use three coordinates per position and a 3×3 matrix per rotation. Use finite values for poses and arm angles.
  Errors for invalid positions or rotations give the zero-based frame number.
  Use right-handed orthonormal axes. Remove scale, shear and reflections. To allow rounding, each squared column
  length may differ from one by up to 0.002 and each pairwise dot product from zero by the same amount.
- A change of exactly 180 degrees has no unique direction. Include an intermediate pose and resample at a uniform
  rate. This applies to the last-to-first transition of a loop too.
- With `loop=False`, the spline assumes the first and last translational accelerations equal their nearest neighbours.
- `loop=True` is for motion whose last frame is followed by its first, such as walking or running in place. For motion
  that travels, subtract the travel or use `loop=False`.
- The input contains accelerations: small jitter in the position becomes strong sway. Smooth captured motion first.
- Keep the original input rate. At 30 fps the sway in running was 4 to 12% smaller.

### Making the nine numbers yourself

| Index | Meaning | Unit |
|---|---|---|
| 0 to 2 | gravity minus the acceleration of the thorax (left, up, forward) | m/s² |
| 3 to 5 | angular velocity about left, up, forward (right-hand rule) | rad/s |
| 6 to 8 | angular acceleration | rad/s² |

All in the thorax frame. Standing still is `(0, -9.80665, 0, 0, 0, 0, 0, 0, 0)`, available as `AT_REST`.
The sign is opposite to that of an accelerometer, which reads +9.8 upwards at rest.

### Arm swing

`arm` (−1 to 1) stands for the skin being pulled by the arms. `arm_swing(left, right)` computes it from the upper-arm
angles seen from the thorax (degrees, hanging = 0, forward = +); a difference of 62 degrees gives 1. Give both sides the
same value. Use 0 if the arms do not swing or you do not know. Raised arms are not modelled.

## 5. Step through the frames

```python
left = SwayModel(400, "bra", adult=True, side="L")
right = SwayModel(400, "bra", adult=True, side="R")
if len(drives) != len(arms):
    raise ValueError("expected one arm sample per frame")
frames = []
for lap in range(4):                            # let a loop settle for about three laps
    for i, (d, a) in enumerate(zip(drives, arms), start=lap * len(drives)):
        l = left.step(1 / fps, d, a, frame_index=i)
        r = right.step(1 / fps, d, a, frame_index=i)
        if lap == 3:
            frames.append((l, r))
```

- **Create one model per side outside the loop.** The first `step()` initializes the state. Time advances from
  the second call. The first sample can already return a nonzero displacement, so rebuilding the model
  every frame can look plausible. For vigorous motion, start at `AT_REST` or run a few laps first.
- The optional `frame_index` counts successful calls from zero after construction or `reset()`. Keep counting
  across laps. Calls without an index also count. A mismatch raises `ValueError` before updating the state,
  so you can retry with the expected index. Omitting the index or always passing zero cannot detect recreation.
- A failed step preserves history and the counter. Check seconds, metres and radians. If only this frame was wrong, correct it and retry the same index on the affected side.
- If earlier input was wrong, correct it, call `reset()` and replay the whole clip. Convert degrees per second to radians per second before use. A restored older snapshot without a counter starts numbering at zero.
- The default limit is 1,000 substeps per update (2 seconds). Check the time unit and use `reset()` across cuts. For an intentional long interval, set a positive integer `max_substeps` at construction or pass `--max-substeps` on the command line.
- The model remembers the past. Give it **every frame, in order**. It cannot run backwards.
- Call `reset()` at a cut, a teleport or a change of motion.
- For large sizes with `"none"`, laps of the same motion can differ a little from each other.

### Exporting at 30 fps

`bake()` processes one evenly sampled clip from rest with the current model settings. It leaves live
`step()` history and the frame counter untouched. Pass the whole continuous motion in one call.

```python
# Keep the original 60 fps poses. Only the output is sampled at 30 fps.
drives = drive_from_poses(positions, rotations, fps=60)
frames = model.bake(drives, fps=60, output_fps=30)
```

Keep the original position precision. Differentiating coarsely rounded positions at a higher rate can amplify errors.
For a 30 fps source, differentiate the original poses at 30 fps. Repeating poses creates acceleration spikes.

```python
drives = drive_from_poses(positions, rotations, fps=30)
frames = model.bake(drives, fps=30)
trial = model.bake(drives, fps=30, interpolation="cubic")  # optional for running
smooth = model.bake(drives, fps=30, output_fps=60, interpolation="linear")
```

- Supply one value per frame in `arms` or omit it for zero swing.
- By default no interpolation is applied. Both `"linear"` and `"cubic"` insert one intermediate drive
  and arm sample per interval and run at twice the input rate. Four-point cubic uses linear ends and
  clamps interpolated arm swing to the range −1 to 1. Check for overshoot at sudden changes of direction.
- `output_fps` must divide the calculation rate and defaults to the input rate. Output starts at zero
  and ends at the final output tick within the clip. For example, 31 samples at 30 fps span one second
  and give 61 samples at 60 fps.
- Interpolation cannot recover lost high frequencies or missed peaks. See [bake_30fps.py](../examples/bake_30fps.py).

### Starting mid-motion and baking loops

If earlier motion is available, include it and keep only the desired output interval.
Otherwise, see `bake_with_lead` in the [example](../examples/bake_30fps.py).
It prepends 1.5 seconds at rest with zero arm swing and fades in both inputs over the first
0.2 seconds of the clip. This changes the opening motion. Trim the lead using its duration
in seconds multiplied by the **output** frame rate.

For a loop, supply one cycle without a duplicate end pose. Use an even number of samples per
cycle when exporting from 60 to 30 fps. Bake three cycles together and keep the last one.
Increase the cycle count if the motion needs longer to settle.

```python
cycle = list(drive_from_poses(positions, rotations, fps=60, loop=True))
assert len(cycle) % 2 == 0
frames = model.bake(cycle * 3, fps=60, arms=list(arms) * 3, output_fps=30)
last_cycle = frames[-(len(cycle) // 2):]
```

## 6. Make the sway stronger

The standard setting follows the FEM. For larger, more expressive motion there are two parameters.

| Parameter | Range | Standard | Effect |
|---|---|---|---|
| `softness` | 1 to 2 | 1 | Larger: softer tissue and support. **The sway becomes wider** |
| `damping` | 1 down to 0.25 | 1 | Smaller: the sway dies out slower. **It lasts longer after a stop** |

```python
model = SwayModel(400, "bra", adult=True, softness=1.5)               # wider
model = SwayModel(400, "bra", adult=True, softness=1.5, damping=0.5)  # wider and longer
model.tune(softness=1.2)                                              # change it during the motion
```

### How much it changes

The unseen run, all 36 cases. The range is relative to the standard setting. The ring-down is the time from the stop of
the thorax until the tip stays within 1 mm. Median (smallest to largest):

| Setting | Vertical range | Ring-down (s) |
|---|---|---|
| standard | 1 | 0.41 (0.09 to 2.99) |
| `softness=1.25` | 1.25 (1.08 to 1.49) | 0.56 |
| `softness=1.5` | 1.50 (0.93 to 2.05) | 0.62 |
| `softness=2` | 2.00 (0.93 to 2.75) | 0.73 |
| `damping=0.75` | 1.07 (0.96 to 1.20) | 0.56 |
| `damping=0.5` | 1.17 (0.94 to 1.49) | 0.65 |
| `damping=0.25` | 1.30 (0.95 to 2.10) | 1.30 |
| `softness=1.5, damping=0.5` | 1.71 (1.33 to 2.65) | 0.91 |

Every case is in [`validation/tuning.csv`](../validation/tuning.csv).

### Choosing values

- **Start with `softness` alone, 1.2 to 1.5.** The range grows by about that factor.
- Lower `damping` towards 0.5 if the sway should last longer after a stop.
- With `"none"`, `damping` hardly changes the range in running; only the ring-down gets longer.
- From 743.54 mL with `"none"`, the motion is already near its limit. More `softness` adds little and can even reduce it.
- Sports bras move too little at the standard setting, so raising `softness` to taste is a reasonable use.

**These two are for the look.** Only the standard setting (1 and 1) was compared with FEM, and nothing was compared with
measurements. Do not read the values as material stiffness or use them to compare garments. Settings weaker than the
standard are not available.

## 7. Apply it to a character

![Layout of the 19 points](points.svg)

T, U, M, N, B are rows from top to bottom; numbers go from the inner to the outer side. **N3 is the tip.**
`model.rest` gives the standing positions and `model.positions(moved)` the moved ones.

### A. Move vertices (keeps the change of shape)

1. Once, in the rest pose, compute the weight of each of the 19 points for each vertex: large when near, 0 when far.
2. In each frame, add up `weight x displacement of the point`.
3. Turn the sum into world axes with the body rotation, and add it to the vertex **after skinning**.

In `examples/character.py`, `vertex_weights()` does step 1 and the end of `main()` steps 2 and 3. Adjust `reach`
(where the influence ends) and `spread` (smoothness) to your mesh.

### B. Move one bone (games, light models)

Translate the breast bone by `moved["N3"]`. To turn it as well, rotate the direction from the bone's root to `rest["N3"]`
onto the direction to `rest["N3"] + moved["N3"]`. The shape does not change, but it is simple.

In both cases switch off the engine's own spring simulation for that bone. Otherwise it sways twice.

## 8. Command line

Other programs can exchange CSV files.

```bash
natupy input.csv --volume 400 --condition bra --adult -o out.csv
natupy input.csv --volume 400 --condition bra --adult --side R --softness 1.5 --damping 0.5 -o right.csv
cat input.csv | natupy - --volume 743.54 --adult > out.csv
```

- The first line of the input is `t,fx,fy,fz,wx,wy,wz,ax,ay,az,p`: seconds, the [nine numbers](#making-the-nine-numbers-yourself),
  and the arm swing.
- Include each required column exactly once, in any order. Each row must match the header width. Use different input and output files.
- Keep `t` finite and strictly increasing across laps. Errors identify the first invalid frame starting at zero.
- The output is `t,T1_x_mm,T1_y_mm,...` in **millimetres**.
- `--adult` is required.
- `validation/run_unseen.csv` is a sample (one cycle of a run). For a loop, write about three laps in the file and use the
  last one.

## 9. Troubleshooting

| Symptom | Usual cause |
|---|---|
| Sway looks wrong, or `frame_index=1, expected 0` | Reuse the same model. Do not construct or reset it every frame. |
| No sway, or very little | Wrong unit of length, wrong `fps`, or `reset()` in every frame |
| Stuck at the limit | Centimetres instead of metres, or gravity with the wrong sign. Standing still must give `AT_REST` |
| Sways in the wrong direction | Bone axes not corrected ([section 4](#if-the-bone-has-other-axes)), or axes not converted |
| Large swing only at the start | Not started from standing. Run a few laps first |
| Jumps at the seam of a loop | `loop=True`, but the ends do not meet, or the first frame is repeated at the end |
| Trembles | Jitter in the source motion. Smooth it |
| Both sides lean the same way | The right one was also made with `side="L"` |
| `NotAdultError` | `adult=True` is missing |
| `volume_ml must be one of ...` | A size that is not in the list. The largest is 984.55 mL |

## 10. Reference

| Name | What it does |
|---|---|
| `SwayModel(volume_ml, condition, *, adult, side="L", softness=1, damping=1, max_substeps=1000)` | model of one side |
| `.bake(drives, fps, *, arms=None, output_fps=None, interpolation=None)` | compute a list of displacements for an evenly spaced clip |
| `.step(dt, drive, arm=0, *, frame_index=None)` | advance by `dt` seconds; returns `{point: (left, up, forward)}` in metres |
| `.tune(softness=..., damping=...)` | change the strength, also during a motion |
| `.reset()` | back to standing still; keeps `softness` and `damping` |
| `.rest` | standing positions of the 19 points (m) |
| `.positions(moved)` | standing positions plus displacement |
| `drive_from_poses(positions, rotations, fps, loop=False)` | input for each frame from positions and rotations (3 frames or more) |
| `arm_swing(left_deg, right_deg)` | arm swing from the upper-arm angles |
| `VOLUMES_ML`, `MAX_VOLUME_ML`, `CONDITIONS`, `POINTS` | sizes, largest size, conditions, point names |
| `SOFTNESS_RANGE`, `DAMPING_RANGE`, `AT_REST` | allowed strengths, input for standing still |

In Python one frame takes about 1 ms (one side, 60 fps).
