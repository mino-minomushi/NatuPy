"""Smallest complete use: an animated thorax at 60 fps in, displacement of the tip out."""
import math

from natupy import SwayModel, arm_swing, drive_from_poses

FPS, HZ, FRAMES = 60, 2.5, 24  # one in-place cycle: up and down, with a little twist


def pose(i):
    a = 2 * math.pi * HZ * i / FPS
    yaw = 0.10 * math.sin(a)
    position = (0.0, 1.19 + 0.04 * math.cos(a), 0.0)
    rotation = [[math.cos(yaw), 0, math.sin(yaw)], [0, 1, 0], [-math.sin(yaw), 0, math.cos(yaw)]]
    return position, rotation


positions, rotations = zip(*(pose(i) for i in range(FRAMES)))
drives = drive_from_poses(positions, rotations, FPS, loop=True)
left = SwayModel(400, "sports", adult=True, side="L")
right = SwayModel(400, "sports", adult=True, side="R")
for i in range(4 * FRAMES):
    swing = arm_swing(20 * math.sin(2 * math.pi * HZ * i / FPS), -20 * math.sin(2 * math.pi * HZ * i / FPS))
    a = left.step(1 / FPS, drives[i % FRAMES], swing, frame_index=i)
    b = right.step(1 / FPS, drives[i % FRAMES], swing, frame_index=i)
    if i >= 3 * FRAMES:
        print(f"{i / FPS:.3f} s  left {1000 * a['N3'][1]:+7.2f} mm  right {1000 * b['N3'][1]:+7.2f} mm")
