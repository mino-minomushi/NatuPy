"""Turn an animated thorax into the input of SwayModel."""
import math

from .model import GRAVITY, _cross, _dot

ARM_SWING_DEG = 62.0  # difference between the two upper arms that counts as 1


def _finite(x):
    try:
        return math.isfinite(x)
    except (TypeError, OverflowError):
        return False


def arm_swing(left_deg, right_deg):
    """Arm input from the upper-arm angles seen from the thorax (degrees, hanging = 0, forward = +)."""
    if not (_finite(left_deg) and _finite(right_deg)):
        raise ValueError("both arm angles must be finite")
    return max(-1.0, min(1.0, (float(left_deg) - float(right_deg)) / ARM_SWING_DEG))


def drive_from_poses(positions, rotations, fps, loop=False):
    """Return one nine-number drive per frame.

    positions  world position of the thorax origin (m, y up): on the midline of the trunk,
               placed so that the standing point N3 falls at SwayModel.rest["N3"]
    rotations  3x3 matrices whose columns are the body's left, up and forward axes in the world
    loop       the frame after the last one is the first one again (in-place cycle)

    Consecutive orientations must be less than 180 degrees apart, including the loop seam.
    Accelerations are second derivatives, so smooth captured data before calling this.
    """
    n = len(positions)
    if n != len(rotations) or n < 3:
        raise ValueError("need at least 3 frames and as many rotations as positions")
    if not _finite(fps) or fps <= 0:
        raise ValueError("fps must be finite and positive")
    h = 1.0 / float(fps)
    if not 0 < h * h < math.inf:
        raise ValueError("fps is outside the numeric range for computing acceleration")
    for i, (p, r) in enumerate(zip(positions, rotations)):
        if not _finite_vector(p):
            raise ValueError(f"position at frame {i} must contain three finite coordinates")
        if not _is_rotation(r):
            raise ValueError(f"rotation at frame {i} must be a finite right-handed orthonormal 3x3 matrix")

    acc = zip(*(_spline_second_derivative([p[i] for p in positions], h, loop) for i in range(3)))
    turn = []
    for i in range(n if loop else n - 1):
        j = (i + 1) % n
        delta = _rotation_vector(_relative(rotations[i], rotations[j]), i, j)
        turn.append([x / h for x in delta])
    if loop:
        turn.insert(0, turn[-1])  # the last-to-first interval borders both ends
    omega = [[(a + b) / 2 for a, b in zip(s, t)] for s, t in zip(turn, turn[1:])]
    alpha = [[(b - a) / h for a, b in zip(s, t)] for s, t in zip(turn, turn[1:])]
    if not loop:
        omega = [turn[0]] + omega + [turn[-1]]
        alpha = [alpha[0]] + alpha + [alpha[-1]]
    out = []
    for frame, (a, r, w, dw) in enumerate(zip(acc, rotations, omega, alpha)):
        world = (-a[0], -a[1] - GRAVITY, -a[2])
        row = [sum(r[j][i] * world[j] for j in range(3)) for i in range(3)] + w + dw
        if not all(map(math.isfinite, row)):
            raise ValueError(f"non-finite drive at frame {frame}. Check position units and fps.")
        out.append(row)
    return out


def _finite_vector(v):
    try:
        return len(v) == 3 and all(map(_finite, v))
    except TypeError:
        return False


def _is_rotation(r):
    try:
        if len(r) != 3 or not all(map(_finite_vector, r)):
            return False
    except TypeError:
        return False
    # Allow component rounding to three decimals, but reject scaling, shear and reflection.
    axes = list(zip(*r))
    for i, axis in enumerate(axes):
        if abs(_dot(axis, axis) - 1) > 0.002 or any(abs(_dot(axis, b)) > 0.002 for b in axes[:i]):
            return False
    return _dot(_cross(axes[0], axes[1]), axes[2]) > 0


def _relative(a, b):
    """a^T b: the rotation from frame a to frame b, seen from the body."""
    return [[sum(a[k][i] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _rotation_vector(r, i, j):
    axis = (r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1])
    sine = math.sqrt(sum(t * t for t in axis)) / 2
    angle = math.atan2(sine, (r[0][0] + r[1][1] + r[2][2] - 1) / 2)
    # Equivalent half-turns can differ by several ulps after composing rotations.
    if math.pi - angle <= 1e-12:
        raise ValueError(f"ambiguous 180-degree rotation between frames {i} and {j}. Add an intermediate pose.")
    k = 0.5 if angle < 1e-6 else angle / (2 * sine)
    return [k * t for t in axis]


def _spline_second_derivative(y, h, loop):
    """Second derivatives of the cubic spline through y; the end frames repeat their neighbours."""
    if loop:
        # Keep the existing natural spline on the padded cycle. Discard the artificial ends.
        pad = 12
        y = [y[i % len(y)] for i in range(-pad, len(y) + pad)]
    n = len(y)
    c, d = [0.0] * n, [0.0] * n
    for i in range(1, n - 1):
        m = 4 - c[i - 1]
        if not loop:
            # Substitute s[0] = s[1] and s[-1] = s[-2] in the tridiagonal system.
            # With three samples both substitutions affect the same equation.
            m += (i == 1) + (i == n - 2)
        c[i] = 1 / m
        d[i] = (6 * (y[i + 1] - 2 * y[i] + y[i - 1]) / (h * h) - d[i - 1]) / m
    s = [0.0] * n
    for i in range(n - 2, 0, -1):
        s[i] = d[i] - c[i] * s[i + 1]
    if loop:
        return s[pad:-pad]
    s[0], s[-1] = s[1], s[-2]
    return s
