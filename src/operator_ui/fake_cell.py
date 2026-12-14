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
        if self._model():
            self.position = [0.0] * 6                      # all zero = tool pointing down: a good IK seed
            self.position = self._joints_from_tcp(self.tcp_pose)
        self.mode = "disabled"
        self.moving = False
        self.width = 0.05
        self.grip = False
        self.disconnected = False
        self.calls: list[str] = []
        self._t0 = time.time()
        # simulated ports: {"x", "y", "surface_z", "tol"} (m). Misaligned below the surface -> contact force.
        self.holes: list[dict] = []
        self.plugs: list[dict] = []          # {"pose", "width"}: plugs in their holders, pose = the taught grip
        self.plug_shift: list[float] | None = None   # how the plug is held (as grip.py), None = as taught
        self.model_error = (0.003, -0.002, 2.0)      # the fake model grips this far off: m along tool x, z, degrees about y
        self.model_calls = 0
        self._servo: dict | None = None
        self.stiffness_n_per_mm = 12.0
        self.contact_n = 0.0
        self.est_bias_n = 0.0   # tests: the real estimate's pose-dependent offset (e.g. 117 N after a far teleop move)
        self.snag: list[float] | None = None   # where the cable got stuck: it pulls harder with every mm from here
        self.snag_n_per_mm = 3.0
        self.recording: dict | None = None
        self.last_episode: dict | None = None
        self.jog_on = False
        self.teleop_device = "SpaceMouse (mock)"
        self.time_scale = 1.0  # tests set < 1 to run motions faster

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
            elif fault == "cable_stuck":
                self.snag = list(self.tcp_pose[:3])
            elif fault == "cable_free":
                self.snag = None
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
            pull = self.snag_n_per_mm * 1000 * math.dist(self.tcp_pose[:3], self.snag) if self.snag else 0.0
            est = [0.7 + pull + 0.1 * math.sin(t), -2.2 + 0.1 * math.cos(t),
                   -4.7 - pressing - self.contact_n - self.est_bias_n + random.gauss(0, 0.05),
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
        if camera == "cam2":   # overhead: a dark board with two textured ports at the seeded port poses (400,-100) / (400,0) mm
            px = lambda bx, by: (int(320 + bx * 400), int(240 - by * 400))
            cv2.rectangle(img, px(0.33, 0.06), px(0.47, -0.16), (35, 35, 35), -1)
            a = px(0.40, -0.10)        # Port A: green card with three slots
            cv2.rectangle(img, (a[0] - 14, a[1] - 9), (a[0] + 14, a[1] + 9), (40, 150, 40), -1)
            for k in (-8, 0, 8):
                cv2.rectangle(img, (a[0] + k - 2, a[1] - 6), (a[0] + k + 2, a[1] + 6), (230, 230, 230), -1)
            b = px(0.40, 0.0)          # Port B: blue square with a white ring
            cv2.rectangle(img, (b[0] - 11, b[1] - 11), (b[0] + 11, b[1] + 11), (200, 120, 30), -1)
            cv2.circle(img, b, 6, (240, 240, 240), 2)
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
        if self._servo:
            raise CellError("refused: the servo is running: servo_stop() first")
        self._stop.clear()
        self.moving = True
        duration *= self.time_scale
        t0 = time.time()
        try:
            while True:
                frac = min(1.0, (time.time() - t0) / max(duration, 1e-3))
                with self._lock:
                    apply(frac)
                if frac >= 1.0:
                    return "done"
                if self._stop.wait(min(0.02, max(duration / 5, 0.002))):
                    if self.mode == "protective_stop":
                        raise CellError("protective stop: the controller ended the move")
                    if self.mode == "emergency_stop":
                        raise CellError("emergency stop: the controller ended the move")
                    raise CellError("stopped: the move ended early (stop)")
        finally:
            self.moving = False

    def _contact_limit(self, pose):
        """Clamp a target that would push into the board next to a hole; set the contact force."""
        if self.plug_shift:  # what meets the port is the plug, not the tool: look where the plug goes
            from .grip import compose
            real, held = list(pose), self.plug_shift
            self.plug_shift, tool = None, self.tcp_pose
            self.tcp_pose = compose(tool, held)
            plug = compose(real, held)
            z = self._contact_limit(plug)[2]
            self.tcp_pose, self.plug_shift = tool, held
            real[2] += z - plug[2]
            return real
        pose = list(pose)
        self.contact_n = 0.0
        for h in self.holes:
            inside = self.tcp_pose[2] < h["surface_z"] - 0.0018 and math.dist(self.tcp_pose[:2], (h["x"], h["y"])) < 0.002
            if inside and pose[2] < h["surface_z"] - 0.0018:  # the port holds the plug: it only gives a little sideways
                if "detent_z" in h:
                    if math.dist(pose[:2], self.tcp_pose[:2]) > 0.0005:
                        h["freed"] = True  # a wiggle gets it past the detent
                    if pose[2] < h["detent_z"] and not h.get("freed"):
                        pose[2], self.contact_n = h["detent_z"], 45.0
                if "latch_z" in h:
                    if pose[2] < h["latch_z"] + 0.0005:
                        h["latched"] = True
                    if h.get("latched") and pose[2] > h["latch_z"]:
                        self.contact_n = -8.0 * 1000 * (pose[2] - h["latch_z"])  # the latch pulls back
                return pose
            d_xy = math.dist(pose[:2], (h["x"], h["y"]))
            if d_xy < 0.015 and d_xy > h["tol"] and pose[2] < h["surface_z"]:
                penetration = min(h["surface_z"] - pose[2], 0.0015)  # 1.5 mm compliance, then it jams
                pose[2] = h["surface_z"] - penetration
                self.contact_n = self.stiffness_n_per_mm * penetration * 1000
        return pose

    def move_l(self, pose, speed: float = 0.0, acceleration: float = 0.0) -> str:
        self._check_link(); self._log("move_l")
        self._require_ready("move_l")
        n0 = self.contact_n
        pose = self._contact_limit(pose)
        n1, self.contact_n = self.contact_n, n0  # the force builds up during the move, not at its start
        start = list(self.tcp_pose)
        dist = math.dist(start[:3], pose[:3])
        dur = max(0.1, dist / (speed or 0.05))

        def apply(f):
            self.tcp_pose = [a + (b - a) * f for a, b in zip(start, pose)]
            self.contact_n = n0 + (n1 - n0) * f
            self.position = self._joints_from_tcp(self.tcp_pose)
        return self._run_motion(dur, apply)

    # Kinematics: the real 850 model (kinematics.py, same URDF as the 3D view), so joints and tool pose belong
    # together and the 3D twin shows the arm where the tool is. Falls back to a linear stand-in without numpy.
    K = 2.0
    _J0 = [-1.324, -0.919, -1.385, 4.937, -0.163, -0.066]
    _T0 = [0.30, -0.20, 0.25]
    _kin = None

    @classmethod
    def _model(cls):
        if cls._kin is None:
            try:
                from .kinematics import UF850
                cls._kin = UF850()
            except Exception:  # noqa: BLE001
                cls._kin = False
        return cls._kin

    def _joints_from_tcp(self, tcp):
        kin = self._model()
        if kin:
            q, _err = kin.ik(list(tcp[:3]) + list(tcp[3:7]), self.position, tol=1e-16)
            return [float(v) for v in q]
        j = list(self.position)
        for i in range(3):
            j[i] = self._J0[i] + self.K * (tcp[i] - self._T0[i])
        return j

    def _tcp_from_joints(self, joints):
        kin = self._model()
        if kin:
            return [float(v) for v in kin.fk_pose(joints)]
        t = list(self.tcp_pose)
        for i in range(3):
            t[i] = self._T0[i] + (joints[i] - self._J0[i]) / self.K
        return t

    def move_j(self, joints, speed: float = 0.0, acceleration: float = 0.0) -> str:
        self._check_link(); self._log("move_j")
        self._require_ready("move_j")
        self.contact_n = 0.0
        start = list(self.position)
        dur = max(0.3, max(abs(a - b) for a, b in zip(start, joints)) / (speed or 0.1))

        def apply(f):
            self.position = [a + (b - a) * f for a, b in zip(start, joints)]
            self.tcp_pose = self._tcp_from_joints(self.position)
        return self._run_motion(dur, apply)

    def move_c(self, via, pose, speed: float = 0.0, acceleration: float = 0.0) -> str:
        return self.move_l(pose, speed, acceleration)

    # ----- servo: follows the last batch of timed joint targets
    def servo_start(self) -> str:
        self._check_link(); self._log("servo_start")
        self._require_ready("servo_start")
        self._stop.clear()
        self._servo = {"t0": time.time(), "from": list(self.position), "times": [0.0], "pos": [list(self.position)]}
        threading.Thread(target=self._servo_loop, args=(self._servo["t0"],), daemon=True).start()
        return "servo on"

    def servo(self, times, positions) -> str:
        self._check_link()
        with self._lock:
            if not self._servo:
                raise CellError("servo refused: the servo ended (stopped)")
            self._servo.update(t0=time.time(), times=list(times), pos=[list(p) for p in positions])
            self._servo["from"] = list(self.position)
        return "ok"

    def _servo_loop(self, _id):
        self.moving = True
        while not self._stop.wait(0.01):
            with self._lock:
                s = self._servo
                if not s:
                    break
                t, t_a, a = time.time() - s["t0"], 0.0, s["from"]
                for t_b, b in zip(s["times"], s["pos"]):
                    if t < t_b:
                        f = (t - t_a) / max(t_b - t_a, 1e-6)
                        self.position = [x + (y - x) * f for x, y in zip(a, b)]
                        break
                    t_a, a = t_b, b
                else:
                    self.position = list(a)
                self.tcp_pose = self._tcp_from_joints(self.position)
        self._servo, self.moving = None, False

    def servo_stop(self) -> str:
        self._log("servo_stop")
        self._servo = None
        while self.moving:
            time.sleep(0.005)
        return "servo off"

    def fake_model(self, cfg: dict, taught: dict | None):
        """Stands in for the trained model: drives in a straight line to the plug, a little off, then closes."""
        return FakeModel(self, cfg, taught)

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
        plug = next((p for p in self.plugs if math.dist(p["pose"][:3], self.tcp_pose[:3]) < 0.015), None)
        if target > 0.03:
            self.plug_shift = None
        elif plug and start > 0.03:
            from .grip import plug_shift
            target = max(target, plug["width"])
            self.plug_shift = plug_shift(plug["pose"], self.tcp_pose)

        def apply(f):
            self.width = start + (target - start) * f
        self._run_motion(0.6, apply)
        self.grip = target < 0.008 or (plug is not None and target < 0.03)
        return {"width": self.width, "holding": self.grip, "reached_goal": not self.grip}

    def gripper_open(self) -> str:
        self.gripper_move(0.1, 20)
        return "opened"

    def gripper_close(self) -> str:
        self.gripper_move(0.0, 20)
        return "closed"

    def fingertip_wrench(self):
        """Mock RG2-FT pads: grip force on Fz (opposite signs, the pads face each other), axial shear on x:
        + while pushing into a port (contact), - while a stuck cable pulls back."""
        self._check_link()
        with self._lock:
            grip = 15.0 if self.grip else 0.0
            pull = self.snag_n_per_mm * 1000 * math.dist(self.tcp_pose[:3], self.snag) if self.snag else 0.0
            axial = (self.contact_n - pull) / 2      # per finger
            n = lambda: random.gauss(0, 0.15)
            return ([axial + n(), n(), -grip + n(), 0.0, 0.0, 0.0],
                    [axial + n(), n(), grip + n(), 0.0, 0.0, 0.0])

    # ----- recording + teleop (mock)
    def record_start(self, task: str) -> str:
        self._check_link()
        if self.recording:
            raise CellError("record_start refused: already recording")
        self.recording = {"task": task[:1000], "t0": time.time(), "episode": f"mock_{int(time.time())}"}
        return f"recording {self.recording['episode']}"

    def record_stop(self, keep: bool = True, outcome=None, score=None) -> str:
        self._check_link()
        if not self.recording:
            raise CellError("record_stop refused: not recording")
        r = self.recording
        self.last_episode = {"episode": r["episode"], "task": r["task"], "seconds": round(time.time() - r["t0"], 1),
                             "kept": keep, "outcome": outcome}
        self.recording = None
        return f"{'kept' if keep else 'discarded'} {r['episode']}"

    def record_status(self) -> dict:
        self._check_link()
        r = self.recording
        return {"recorder": {"recording": bool(r), "episode": r and r["episode"], "task": r and r["task"],
                             "seconds": r and round(time.time() - r["t0"], 1), "last": self.last_episode,
                             "free_gb": 104.7},
                "uploads": {"queue": 0, "uploading": None, "uploaded": [], "error": None, "blocked": [],
                            "store": "mock"}}

    def jog_start(self, gripper_force=None) -> str:
        self._check_link()
        if not self.teleop_device:
            raise CellError("jog_start refused: no DualShock 3 or SpaceMouse plugged into the Jetson")
        self._require_ready("jog_start")
        self.jog_on = True
        return "jogging on"

    def jog_stop(self) -> str:
        self._check_link()
        self.jog_on = False
        return "jogging off"

    def jog_status(self) -> dict:
        self._check_link()
        return {"on": self.jog_on, "why": "" if self.jog_on else "not started: jog_start()",
                "device": self.teleop_device, "mode": "cartesian" if self.jog_on else None, "warnings": []}

    def gripper_stop(self) -> str:
        self._stop.set()
        return "gripper stopped"


class FakeModel:
    def __init__(self, cell: FakeCell, cfg: dict, taught: dict | None):
        from .geometry import axis_angle_quat
        from .grip import compose
        self.cell, (dx, dz, deg) = cell, cell.model_error
        goal = compose(taught["tcp_pose"], [dx, 0.0, dz, *axis_angle_quat("y", math.radians(deg))])
        self.goal = cell._model().ik(goal, taught["joints"], tol=1e-16)[0] if cell._model() else taught["joints"]

    def fingertip_height(self, joints) -> float:
        return self.cell._tcp_from_joints(list(joints))[2]

    def plan(self, timeout_ms=None):
        self.cell.model_calls += 1
        time.sleep(0.05)
        here = list(self.cell.position)
        way = [float(g) - h for g, h in zip(self.goal, here)]
        steps = max(1, math.ceil(max(abs(w) for w in way) / 0.02))
        targets = [[h + w * min(1.0, k / steps) for h, w in zip(here, way)] for k in range(1, 17)]
        return 0.05, here, targets, [1.0 if k > steps else 0.0 for k in range(1, 17)]

    def close(self):
        pass


def seed_demo(cell: "FakeCell", poses, by: str = "mock") -> list[str]:
    """Mock only: teach a full set of poses and add two ports, so a full run can be shown without the robot.

    Port A's hole is 0.6 mm off the taught pose: the first insert jams, the spiral search finds it (a recovery
    the demo can show). Port B: see below.
    """
    down = [1.0, 0.0, 0.0, 0.0]
    layout = {
        "start_A": (0.25, -0.30, 0.100), "approach_start_A": (0.25, -0.30, 0.150),
        "port_A": (0.40, -0.10, 0.120), "approach_port_A": (0.40, -0.10, 0.135),
        "start_B": (0.25, -0.20, 0.100), "approach_start_B": (0.25, -0.20, 0.150),
        "port_B": (0.40, 0.00, 0.120), "approach_port_B": (0.40, 0.00, 0.135),
        "home": (0.30, -0.20, 0.250),
    }
    for name, xyz in layout.items():
        tcp = list(xyz) + down
        poses.save(name, cell._joints_from_tcp(tcp), tcp, by)
    cell.plugs = [{"pose": [*layout["start_A"], *down], "width": 0.014}, {"pose": [*layout["start_B"], *down], "width": 0.006}]
    # end B shows the tap search: the hole is 0.85 mm off and the plug sticks once on its way in
    b = list(layout["port_B"][:2]) + [0.128] + down
    poses.save("entry_B", cell._joints_from_tcp(b), b, by)
    cell.holes = [
        {"x": 0.40 + 0.0006, "y": -0.10, "surface_z": 0.130, "tol": 0.00035},
        {"x": 0.40 + 0.0006, "y": 0.0006, "surface_z": 0.130, "tol": 0.00035, "detent_z": 0.1225, "latch_z": 0.120},
    ]
    return [*layout, "entry_B"]
