"""Small pose helpers: poses are [x, y, z, qx, qy, qz, qw] in metres, base frame (as cell-api)."""

from __future__ import annotations

import math


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_normalize(q):
    n = math.sqrt(sum(v * v for v in q)) or 1.0
    return [v / n for v in q]


def axis_angle_quat(axis: str, angle_rad: float):
    h = angle_rad / 2.0
    s, c = math.sin(h), math.cos(h)
    return {"x": [s, 0, 0, c], "y": [0, s, 0, c], "z": [0, 0, s, c]}[axis]


def jog_pose(pose, axis: str, step: float):
    """New pose after a jog in the base frame.

    axis: x|y|z (step in metres) or rx|ry|rz (step in radians, rotation about the base axis, tool position kept).
    """
    p = list(pose)
    if axis in ("x", "y", "z"):
        p["xyz".index(axis)] += step
        return p
    if axis in ("rx", "ry", "rz"):
        q = quat_mul(axis_angle_quat(axis[1], step), p[3:7])
        p[3:7] = quat_normalize(q)
        return p
    raise ValueError(f"unknown jog axis {axis!r}")


def quat_to_rpy_deg(q):
    """Roll, pitch, yaw in degrees (for display only)."""
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return [math.degrees(roll), math.degrees(pitch), math.degrees(yaw)]
