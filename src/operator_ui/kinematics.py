"""Forward / inverse kinematics of the UFactory 850 from static/robot/uf850.urdf (the 3D view's model).

Used by the MOCK cell only, so that its joint angles and its tool pose belong together (the 3D twin then shows the
arm where the tool is). The real robot computes its own kinematics; nothing here is sent to it.
FK checked against the real C-06 on 12 Dec: 2.5 mm / 0.2 deg from the cell's own tcp_pose.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(__file__).parent / "static" / "robot" / "uf850.urdf"
CHAIN = ["J1", "J2", "J3", "J4", "J5", "J6", "tool0_joint", "tcp_joint"]


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(xyz, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    n = math.sqrt(sum(v * v for v in q))
    return [v / n for v in q]


class UF850:
    def __init__(self, urdf: Path = URDF):
        root = ET.parse(urdf).getroot()
        joints = {j.get("name"): j for j in root.findall("joint")}
        self.steps = []          # (fixed transform, is_revolute)
        self.limits = []
        for n in CHAIN:
            j = joints[n]
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz").split()]
            rpy = [float(v) for v in o.get("rpy").split()]
            rev = j.get("type") == "revolute"
            self.steps.append((_tf(xyz, _rpy(*rpy)), rev))
            if rev:
                lim = j.find("limit")
                self.limits.append((float(lim.get("lower")), float(lim.get("upper"))))

    def fk(self, q) -> np.ndarray:
        T = np.eye(4)
        i = 0
        for F, rev in self.steps:
            T = T @ F
            if rev:
                T = T @ _tf([0, 0, 0], _rpy(0, 0, q[i]))
                i += 1
        return T

    def fk_pose(self, q) -> list[float]:
        T = self.fk(q)
        return list(T[:3, 3]) + R_to_quat(T[:3, :3])

    def ik(self, pose, q0, iters: int = 200, tol: float = 1e-9) -> tuple[list[float], float]:
        """Damped least squares from q0. Returns (q, position error in m)."""
        target_p = np.array(pose[:3])
        target_R = quat_to_R(pose[3:7])
        q = np.array(q0, dtype=float)
        lam = 1e-3
        for _ in range(iters):
            T = self.fk(q)
            e_p = target_p - T[:3, 3]
            Re = target_R @ T[:3, :3].T
            ang = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]]) * 0.5
            e = np.concatenate([e_p, ang])
            if float(e @ e) < tol:
                break
            J = np.zeros((6, 6))
            h = 1e-6
            for k in range(6):
                dq = q.copy()
                dq[k] += h
                Td = self.fk(dq)
                J[:3, k] = (Td[:3, 3] - T[:3, 3]) / h
                Rd = Td[:3, :3] @ T[:3, :3].T
                J[3:, k] = np.array([Rd[2, 1] - Rd[1, 2], Rd[0, 2] - Rd[2, 0], Rd[1, 0] - Rd[0, 1]]) * 0.5 / h
            q = q + J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e)
            q = np.array([min(max(v, lo), hi) for v, (lo, hi) in zip(q, self.limits)])
        err = float(np.linalg.norm(target_p - self.fk(q)[:3, 3]))
        return list(q), err
