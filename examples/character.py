"""From a character's chest bone to moved vertices: the whole path, with made-up data.

Copy the three functions below into your own exporter or add-on. Everything here is in metres,
y up, and the character faces +z in the rest pose (see docs/USAGE.md for other conventions).
"""
import math

from natupy import SwayModel, drive_from_poses

MODEL_HEIGHT = 1.70  # m, height of the adult body the model was made from


def mul(r, v):
    return [sum(r[i][j] * v[j] for j in range(3)) for i in range(3)]


def thorax_from_bone(bone_positions, bone_rotations, rest_position, rest_rotation, tip, n3):
    """Chest bone (world position and 3x3 rotation per frame) -> thorax origin and body axes.

    tip  world position of the left tip in the rest pose
    n3   model.rest["N3"] multiplied by the size of the character (height / 1.70)
    """
    if len(bone_positions) != len(bone_rotations):
        raise ValueError("expected the same number of bone positions and rotations")
    origin = [rest_position[0], tip[1] - n3[1], tip[2] - n3[2]]  # on the midline
    offset = [a - b for a, b in zip(origin, rest_position)]
    positions, rotations = [], []
    for p, r in zip(bone_positions, bone_rotations):
        # Turn since the rest pose. At rest this is the identity: left = +x, up = +y, forward = +z.
        body = [[sum(r[i][k] * rest_rotation[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
        positions.append([a + b for a, b in zip(p, mul(body, offset))])
        rotations.append(body)
    return positions, rotations


def vertex_weights(vertex, tip, rest, size=1.0, spread=0.022, reach=0.05):
    """Weights of the 19 points for one vertex (both in the rest pose). They fade to 0 away from the points."""
    local = [(v - t) / size + n for v, t, n in zip(vertex, tip, rest["N3"])]
    distance = {k: math.dist(local, p) for k, p in rest.items()}
    w = {k: math.exp(-0.5 * (d / spread) ** 2) for k, d in distance.items()}
    q = max(0.0, 1 - min(distance.values()) / reach)
    fade = q * q * (3 - 2 * q)
    total = sum(w.values()) or 1.0
    return {k: fade * x / total for k, x in w.items() if fade * x / total > 1e-4}


def main():
    fps, frames, height, tip = 60, 40, 1.60, (0.095, 1.13, 0.12)
    size = height / MODEL_HEIGHT
    rest_position, rest_rotation = (0.0, 1.10, -0.02), [[1, 0, 0], [0, 0, 1], [0, -1, 0]]  # this bone's z axis points down
    left = SwayModel(400, "bra", adult=True, softness=1.3)
    n3 = [size * x for x in left.rest["N3"]]

    # A made-up in-place cycle: two bounces and one twist.
    bone_p, bone_r = [], []
    for i in range(frames):
        a = 2 * math.pi * i / frames
        yaw = 0.12 * math.sin(a)
        turn = [[math.cos(yaw), 0, math.sin(yaw)], [0, 1, 0], [-math.sin(yaw), 0, math.cos(yaw)]]
        bone_p.append((0.0, 1.10 + 0.035 * math.cos(2 * a), -0.02))
        bone_r.append([[sum(turn[i][k] * rest_rotation[k][j] for k in range(3)) for j in range(3)] for i in range(3)])

    positions, rotations = thorax_from_bone(bone_p, bone_r, rest_position, rest_rotation, tip, n3)
    # The model works at its own size: divide positions by size here, multiply the result by size below.
    drives = drive_from_poses([[x / size for x in p] for p in positions], rotations, fps, loop=True)

    vertices = {"tip": tip, "above": (0.095, 1.19, 0.09), "collarbone": (0.06, 1.32, 0.03)}
    weights = {k: vertex_weights(v, tip, left.rest, size) for k, v in vertices.items()}
    for i in range(4 * frames):  # three laps to settle, then keep the fourth
        moved = left.step(1 / fps, drives[i % frames], frame_index=i)
        if i >= 3 * frames and i % 5 == 0:
            r, row = rotations[i % frames], []
            for k in vertices:
                local = [size * sum(w * moved[p][a] for p, w in weights[k].items()) for a in range(3)]
                world = mul(r, local)  # add this to the skinned vertex position
                row.append(f"{k} {1000 * world[1]:+6.1f} mm up")
            print(f"frame {i % frames:2d}  " + "   ".join(row))


if __name__ == "__main__":
    main()
