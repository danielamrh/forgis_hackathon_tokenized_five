"""FakeCell: the cell-api Cell interface without a robot, for developing and testing the UI (CELL_MOCK=1).

Moves take real time and can be stopped from another thread, like the real cell. Faults can be injected
(protective stop, e-stop, disconnect) to test the recovery flow.
"""

from __future__ import annotations

import math
import random
import threading
import time

from cell_api import CellError

try:
    from cell_api import NoAnswer  # type: ignore
except ImportError:  # older clients
    NoAnswer = CellError

JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
NAN = float("nan")


class FakeCell:
    def __init__(self, *args, **kwargs):
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self.position = [-1.324, -0.919, -1.385, 4.937, -0.163, -0.066]
        self.tcp_pose = [0.30, -0.20, 0.25, 1.0, 0.0, 0.0, 0.0]  # tool pointing down
        self.mode = "disabled"
        self.moving = False
        self.width = 0.05
        self.grip = False
        self.disconnected = False
        self.calls: list[str] = []
        self._t0 = time.time()

    # ----- fault injection (mock only)
    def inject(self, fault: str) -> None:
        with self._lock:
            if fault == "protective_stop":
                self.mode = "protective_stop"
                self._stop.set()
            elif fault == "estop":
                self.mode = "emergency_stop"
                self._stop.set()
            elif fault == "estop_release":
                pass  # stays latched until recover(), like the real 850
            elif fault == "disconnect":
                self.disconnected = True
            elif fault == "reconnect":
                self.disconnected = False
            else:
                raise ValueError(fault)

    def _check_link(self):
        if self.disconnected:
            raise NoAnswer("mock: cell not reachable (injected disconnect)")

    def _log(self, name):
        self.calls.append(name)

    # ----- read
    def capabilities(self) -> dict:
        self._check_link()
        return {
            "robot": "UFactory 850 (MOCK)",
            "joint_names": JOINTS,
            "commands": ["move_j", "move_l", "move_c", "stop", "enable", "recover", "freedrive", "servo", "jog"],
            "state_rate_hz": 125.0,
            "servo_rate_hz": 100.0,
        }

    def state(self) -> dict:
        self._check_link()
        t = time.time() - self._t0
        with self._lock:
            pressing = 3.0 if self.moving else 0.0
            est = [0.7 + 0.1 * math.sin(t), -2.2 + 0.1 * math.cos(t), -4.7 - pressing + random.gauss(0, 0.05),
                   0.4, 0.07, 0.1]
            return {
                "joint_names": JOINTS,
                "position": list(self.position),
                "tcp_pose": list(self.tcp_pose),
                "mode": self.mode,
                "moving": self.moving,
                "age_s": 0.008 + random.random() * 0.004,
                "stamp": time.time(),
                "wrench": [NAN] * 6,
                "effort": [0.0, 48.4, -18.6, -0.1, -0.1, 0.0],
                "extras": {f"estimated_tcp_wrench_{i}": v for i, v in enumerate(est)},
            }

    def gripper_state(self) -> dict:
        self._check_link()
        with self._lock:
            return {"stamp": time.time(), "width": self.width, "busy": False, "grip_detected": self.grip}

    def image(self, camera: str) -> bytes:
        self._check_link()
        try:
            import cv2
            import numpy as np
        except ImportError as e:
            raise CellError(f"mock image needs opencv-python + numpy: {e}")
        img = np.full((480, 640, 3), (60, 60, 60) if camera == "cam1" else (70, 55, 40), np.uint8)
        x, y, z = self.tcp_pose[:3]
        cx, cy = int(320 + x * 400), int(240 - y * 400)
        cv2.circle(img, (cx % 640, cy % 480), 18, (0, 200, 255), -1)
        cv2.putText(img, f"MOCK {camera}", (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        cv2.putText(img, f"x {x*1000:.0f}  y {y*1000:.0f}  z {z*1000:.0f} mm", (12, 470),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 1)
        cv2.putText(img, time.strftime("%H:%M:%S"), (520, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 1)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return buf.tobytes()

    # ----- commands
    def _require_ready(self, what):
        if self.mode in ("protective_stop", "emergency_stop"):
            raise CellError(f"{what} refused: {self.mode.replace('_', ' ')}: recover first")
        if self.mode == "disabled":
            raise CellError(f"{what} refused: the motors are disabled: enable")
        if self.mode == "freedrive":
            raise CellError(f"{what} refused: freedrive is on")

    def _run_motion(self, duration, apply):
        """Simulate a blocking motion of `duration` s; apply(fraction) updates the pose."""
        self._stop.clear()
        self.moving = True
        t0 = time.time()
        try:
            while True:
                frac = min(1.0, (time.time() - t0) / max(duration, 1e-3))
                with self._lock:
                    apply(frac)
                if frac >= 1.0:
                    return "done"
                if self._stop.wait(0.02):
                    raise CellError("stopped: the move ended early (stop)")
        finally:
            self.moving = False

    def move_l(self, pose, speed: float = 0.0, acceleration: float = 0.0) -> str:
        self._check_link(); self._log("move_l")
        self._require_ready("move_l")
        start = list(self.tcp_pose)
        dist = math.dist(start[:3], pose[:3])
        dur = max(0.3, dist / (speed or 0.05))

        def apply(f):
            self.tcp_pose = [a + (b - a) * f for a, b in zip(start, pose)]
            self.position = self._joints_from_tcp(self.tcp_pose)
        return self._run_motion(dur, apply)

    # Fake kinematics: J1..J3 follow x, y, z linearly (K rad per metre), so joints and tool stay consistent and
    # go-to-pose can be tested. Not the 850's real kinematics.
    K = 2.0
    _J0 = [-1.324, -0.919, -1.385, 4.937, -0.163, -0.066]
    _T0 = [0.30, -0.20, 0.25]

    def _joints_from_tcp(self, tcp):
        j = list(self.position)
        for i in range(3):
            j[i] = self._J0[i] + self.K * (tcp[i] - self._T0[i])
        return j

    def _tcp_from_joints(self, joints):
        t = list(self.tcp_pose)
        for i in range(3):
            t[i] = self._T0[i] + (joints[i] - self._J0[i]) / self.K
        return t

    def move_j(self, joints, speed: float = 0.0, acceleration: float = 0.0) -> str:
        self._check_link(); self._log("move_j")
        self._require_ready("move_j")
        start = list(self.position)
        dur = max(0.3, max(abs(a - b) for a, b in zip(start, joints)) / (speed or 0.1))

        def apply(f):
            self.position = [a + (b - a) * f for a, b in zip(start, joints)]
            self.tcp_pose = self._tcp_from_joints(self.position)
        return self._run_motion(dur, apply)

    def move_c(self, via, pose, speed: float = 0.0, acceleration: float = 0.0) -> str:
        return self.move_l(pose, speed, acceleration)

    def stop(self) -> str:
        self._log("stop")
        self._stop.set()
        return "stopped"

    def enable(self, on: bool = True) -> str:
        self._check_link(); self._log(f"enable({on})")
        with self._lock:
            if self.mode in ("protective_stop", "emergency_stop"):
                raise CellError("enable refused: recover first")
            self.mode = "ready" if on else "disabled"
        return "motors enabled, position mode" if on else "motors disabled"

    def recover(self) -> str:
        self._check_link(); self._log("recover")
        with self._lock:
            if self.mode not in ("protective_stop", "emergency_stop"):
                return "nothing to recover"
            self.mode = "ready"
        return "errors cleared, motors enabled, position mode"

    def freedrive(self, on: bool) -> str:
        self._check_link(); self._log(f"freedrive({on})")
        with self._lock:
            if on:
                self._require_ready("freedrive")
                self.mode = "freedrive"
            elif self.mode == "freedrive":
                self.mode = "ready"
        return "freedrive on" if on else "freedrive off"

    def gripper_move(self, width: float, force: float) -> dict:
        self._check_link(); self._log("gripper_move")
        target = max(0.0, min(0.1, width))
        start = self.width

        def apply(f):
            self.width = start + (target - start) * f
        self._run_motion(0.6, apply)
        self.grip = target < 0.008
        return {"width": self.width, "holding": self.grip, "reached_goal": not self.grip}

    def gripper_open(self) -> str:
        self.gripper_move(0.1, 20)
        return "opened"

    def gripper_close(self) -> str:
        self.gripper_move(0.0, 20)
        return "closed"

    def gripper_stop(self) -> str:
        self._stop.set()
        return "gripper stopped"
