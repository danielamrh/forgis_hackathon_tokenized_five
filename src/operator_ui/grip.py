"""Grip correction: the plug never sits in the gripper exactly as it did when the port was taught.

The plug always starts in the same holder, so the arm's pose at the moment of gripping tells how it is held:

    start_X (taught)  the arm's pose with the gripper CLOSED on the plug in its holder
    port_X  (taught)  the arm's pose with the plug in the port, taught WITHOUT opening the gripper in between
    now               the arm's pose when the gripper closed this time

corrected() turns every pose taught with the plug in hand into the pose that brings the plug to the same place now.

Two parallel flat pads centre the plug between them, whatever the arm's position was. So a difference along the closing
direction (the tool's y axis in the cell's tcp_pose, seen on the overhead camera) or a tilt against the pads is gone after gripping and is left out. What stays: the plug
further in or out, further up or down, and turned about the closing direction.

Only right while the holder and the port stay where they were taught, and when the plug did not slip.
"""

from __future__ import annotations

import math

from .geometry import quat_mul, quat_normalize


def _conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def rotate(q, v):
    return quat_mul(quat_mul(q, [*v, 0.0]), _conj(q))[:3]


def compose(a, b):
    """Pose b, given in the frame of pose a, in a's base frame."""
    return [p + d for p, d in zip(a[:3], rotate(a[3:7], b[:3]))] + quat_normalize(quat_mul(a[3:7], b[3:7]))


def inverse(a):
    q = _conj(a[3:7])
    return [-v for v in rotate(q, a[:3])] + q


def angle_deg(q) -> float:
    return math.degrees(2 * math.acos(min(1.0, abs(q[3]))))


def plug_shift(taught, now):
    """Where the plug sits in the gripper now, compared with the taught grip (a pose in the tool's frame)."""
    e = compose(inverse(now), taught)
    n = math.hypot(e[4], e[6])
    turn = [0.0, e[4] / n, 0.0, e[6] / n] if n > 1e-9 else [0.0, 0.0, 0.0, 1.0]
    return [e[0], 0.0, e[2], *turn]


def raw_offset(taught, now) -> tuple[float, float]:
    """(mm, degrees) between two grips, nothing left out: to refuse a grip that is nowhere near."""
    e = compose(inverse(now), taught)
    return math.dist(taught[:3], now[:3]) * 1000, angle_deg(e[3:7])


def corrected(pose, shift):
    """A pose taught with the plug in hand -> the pose that brings the plug to the same place with this grip."""
    return compose(pose, inverse(shift))


def describe(shift) -> str:
    return (f"plug sits {shift[0] * 1000:+.1f} mm sideways, {shift[2] * 1000:+.1f} mm in/out, "
            f"turned {math.degrees(2 * math.atan2(shift[4], shift[6])):+.1f}° compared with the taught grip")
