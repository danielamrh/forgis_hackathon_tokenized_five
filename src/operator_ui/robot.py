"""RobotService: owns the ONE Cell connection. Polls state, runs one motion at a time, logs every action.

Safety rules enforced here (not in the browser):
- one motion at a time; a new motion while busy is refused (never queued: a queue of jogs is dangerous)
- speeds clamped to Limits (low defaults, never above the cell's own limits)
- z floor: no Cartesian target below limits.z_min (the cell has no workspace box)
- motion refused while disconnected, data stale, stopped, disabled or in freedrive
- any motion error -> cell.stop() (best effort) + plain-language error
- contact force above the step's limit -> cell.stop() (force_guard.py)
- STOP bypasses everything and calls cell.stop() at once
"""

from __future__ import annotations

import csv
import json
import math
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

from cell_api import CellError

from .config import LOG_DIR, SNAP_DIR, Settings, fingertip_file, poses_file, tries_file, vision_dir
from .fingertip import FingertipFT, FoxgloveSource, MockSource
from .force_guard import MAX_LIMIT_N, MIN_LIMIT_N, ForceGuard
from . import model_pick
from .geometry import jog_pose, quat_to_rpy_deg
from .poses import PoseStore
from .skills import STEPS as SKILL_STEPS
from .orchestrator import Mission
from .skills import SkillRunner
from .tries import STEPS, TryLog


class Refused(Exception):
    """An action the service will not start; message is plain words for the operator."""


def isnan(v) -> bool:
    return isinstance(v, float) and math.isnan(v)


def classify(connected: bool, stale: bool, mode: str | None, busy: str | None) -> dict:
    """Map raw robot facts to one UI status: level (grey/amber/green/blue/red), text, next action."""
    m = (mode or "").lower()
    if not connected:
        return {"level": "grey", "code": "disconnected", "text": "No connection to the cell",
                "next": "Check the event Wi-Fi. Retrying automatically."}
    if stale:
        return {"level": "amber", "code": "stale", "text": "Robot data is stale",
                "next": "Wait a moment. Motion is blocked until data is fresh."}
    # Order matters: "protective_stop" contains "e_stop", so test protective first.
    if "protective" in m:
        return {"level": "red", "code": "protective_stop", "text": "Protective stop",
                "next": "Remove the cause, then press Recover."}
    if "emergency" in m or m in ("estop", "e_stop", "e-stop"):
        return {"level": "red", "code": "estop", "text": "E-STOP pressed",
                "next": "Release the e-stop at the cell, then press Recover."}
    if "error" in m or "fault" in m or "collision" in m:
        return {"level": "red", "code": "protective_stop", "text": "Protective stop",
                "next": "Remove the cause, then press Recover."}
    if busy:
        return {"level": "blue", "code": "busy", "text": f"Moving: {busy}", "next": "Press STOP (Space) to stop."}
    if m == "disabled":
        return {"level": "amber", "code": "disabled", "text": "Motors off", "next": "Press Enable."}
    if m == "freedrive":
        return {"level": "amber", "code": "freedrive", "text": "Freedrive: move the arm by hand",
                "next": "Turn freedrive off to move with the UI."}
    if m == "ready":
        return {"level": "green", "code": "ready", "text": "Ready", "next": "Jog, gripper, or go to a pose."}
    return {"level": "amber", "code": "unknown", "text": f"Robot mode: {mode}", "next": "Check the cell."}


def plain_error(exc: Exception) -> str:
    """CellError text -> one line the operator can act on."""
    msg = str(exc)
    low = msg.lower()
    name = type(exc).__name__
    if low.startswith("skill failed:"):
        return "Skill failed: " + msg.split(":", 1)[1].strip()
    if low.startswith("force limit"):
        return f"Stopped: {msg}."
    if "modbus exception" in low:   # the tool controller (OnRobot box) refused a write, e.g. exception_code=4
        return ("Gripper refused the command (its controller reports a fault) → press Recover…, then try again. "
                "If it keeps failing: switch the tool power off and on at the cell.")
    if "already recording" in low:
        return "Already recording: stop the current recording first."
    if "not recording" in low:
        return "Not recording."
    if "dualshock" in low or "spacemouse" in low:
        return "No SpaceMouse or gamepad plugged into the cell (ask staff)."
    if name in ("Unreachable", "NoAnswer") or "not reachable" in low or "no answer" in low:
        return "No answer from the cell → check Wi-Fi, then try again."
    if "stopped" in low:
        return "Stopped by STOP."
    if "emergency" in low:
        return "E-stop is pressed → release it at the cell, then Recover."
    if "protective" in low or "recover" in low:
        return "Protective stop → press Recover."
    if "disabled" in low or "enable" in low:
        return "Motors are off → press Enable."
    if "freedrive" in low:
        return "Freedrive is on → turn it off first."
    if "servo" in low:
        return "Servo streaming is running → stop it first."
    if "workspace" in low or "outside" in low or "unreachable pose" in low or "limit" in low:
        return "Target is outside the allowed area."
    if "speed" in low:
        return "Speed refused by the cell."
    return f"Command failed: {msg[:120]}"


class RobotService:
    def __init__(self, settings: Settings, cell):
        self.s = settings
        self.lim = settings.limits
        self.cell = cell
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="motion")
        self._busy: str | None = None
        self._busy_lock = threading.Lock()
        self._state: dict = {}
        self._gripper: dict = {}
        self._connected = False
        self._last_rx = 0.0
        self._conn_error = ""
        self.capabilities: dict = {}
        self.last_error: dict | None = None     # {"text", "details", "time"}
        self.last_result: dict | None = None    # {"text", "time"}
        self.actions: deque = deque(maxlen=60)
        self._cams: dict[str, dict] = {c: {"jpg": None, "t": 0.0, "error": ""} for c in settings.cameras}
        self._running = True
        self.model_looks = False   # the trained model is driving and fetches the images (model_pick.py)
        self.poses = PoseStore(poses_file(settings.mock))
        self.tries = TryLog(tries_file(settings.mock))
        self._busy_label_override: str | None = None   # the skill runner shows its current step here
        # measured push/pull (fingertips, set up below) gets its own two stop limits in the same guard
        self.guard = ForceGuard(self.lim.force_stop_n, cell.state, self.force_vector, cell.stop, self._on_force_trip,
                                measured=self._measured_push_pull, pp_limits=self.lim)
        self.skills = SkillRunner(self)
        self.mission = Mission(self)
        self.pickup_config = model_pick.load_config()
        self.pick_with_model = {"A": False, "B": False}   # who picks the plug up: the trained model or the taught pose
        self.grips: dict[str, list[float]] = {}           # end -> how the plug is held now (grip.py)
        # measured fingertip push/pull (RG2-FT pads), read-only from the cell's Foxglove bridge (or the mock)
        self.fingertip = FingertipFT(fingertip_file(settings.mock))
        self.fingertip.on_value = self.tries.note_push_pull
        if settings.fingertip:
            if settings.mock and hasattr(cell, "fingertip_wrench"):
                self.fingertip.attach(MockSource(cell, self.fingertip.on_sample))
            elif not settings.mock and settings.address:
                self.fingertip.attach(FoxgloveSource(settings.address, settings.foxglove_port, self.fingertip.on_sample))
        # port recognition from the overhead camera (display + Remote target only; moves nothing)
        self.vision = None
        if "cam2" in settings.cameras:
            from .vision import PortVision
            self.vision = PortVision(vision_dir(settings.mock), lambda: self.camera_jpg("cam2"), self.poses.get)
        self._rec: dict = {}
        self._jog: dict = {}
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        from .force_history import ForceHistory
        # live 1 row/s + events; recordings (Start/Stop) in data/logs/force/ (mock: data/logs/mock/force/, never mixed)
        self.history = ForceHistory((LOG_DIR / "mock" if settings.mock else LOG_DIR) / "force", self._history_sample)
        self._log_path = LOG_DIR / f"actions_{datetime.now():%Y%m%d}.csv"
        threading.Thread(target=self._poll_state, name="state", daemon=True).start()
        for cam in settings.cameras:  # one thread per camera: a slow one (cam2, 1920x1200) must not slow the others
            threading.Thread(target=self._poll_camera, args=(cam,), name=f"camera-{cam}", daemon=True).start()

    # ------------------------------------------------------------------ polling
    def _poll_state(self):
        period = 1.0 / self.s.state_hz
        last_grip = last_slow = 0.0
        while self._running:
            t0 = time.time()
            try:
                if not self.capabilities:
                    self.capabilities = self.cell.capabilities()
                st = self.cell.state()
                if t0 - last_grip >= 0.2:            # gripper 5 Hz
                    last_grip = t0
                    self._gripper = self.cell.gripper_state()
                    g = self._gripper
                    # open (> 50 mm) and empty: the pads touch nothing, so their Fz is the sensor offset
                    if isinstance(g.get("width"), (int, float)) and g["width"] > 0.05 and not g.get("grip_detected"):
                        self.fingertip.update_grip_zero()
                        self.grips.clear()   # nothing in the gripper any more
                if t0 - last_slow >= 1.0:            # slow things 1 Hz
                    last_slow = t0
                    self._poll_slow()
                self._state = st
                self._last_rx = time.time()
                self.tries.track_force(self.force_vector(st))
                if not self.guard.armed:  # during motions the guard reads by itself, faster
                    self.guard.sample(st)
                if not self._connected:
                    self.log("system", "connected", "ok")
                self._connected = True
                self._conn_error = ""
            except Exception as e:  # noqa: BLE001  (any failure = no link)
                if self._connected:
                    self.log("system", "connection lost", plain_error(e))
                self._connected = False
                self._conn_error = plain_error(e)
                time.sleep(1.0)
            time.sleep(max(0.0, period - (time.time() - t0)))

    def _poll_slow(self):
        """Recording + teleop status, about once a second. Missing commands are not an error."""
        for attr, fn in (("_rec", "record_status"), ("_jog", "jog_status")):
            try:
                setattr(self, attr, getattr(self.cell, fn)())
            except Exception:  # noqa: BLE001
                pass

    def _poll_camera(self, cam: str):
        period = 1.0 / self.s.camera_fps
        c = self._cams[cam]
        while self._running:
            t0 = time.time()
            if not self._connected:
                c["error"] = "No connection"
            elif not self.model_looks:
                try:
                    c["jpg"] = self.cell.image(cam)
                    c["t"] = time.time()
                    c["error"] = ""
                except Exception as e:  # noqa: BLE001
                    msg = str(e)
                    c["error"] = "Camera not started (ask staff)" if "no answer" in msg.lower() else plain_error(e)
            time.sleep(max(0.05, period - (time.time() - t0)))

    # ------------------------------------------------------------------ status
    @property
    def busy(self) -> str | None:
        return (self._busy_label_override or self._busy) if self._busy else None

    @property
    def jog_on(self) -> bool:
        return bool(self._jog.get("on"))

    @staticmethod
    def force_vector(st: dict) -> list[float | None]:
        """Fx, Fy, Fz in N: the real wrench if measured, else the estimate from motor currents."""
        w = st.get("wrench") or []
        if len(w) >= 3 and not any(isnan(v) for v in w[:3]):
            return [float(v) for v in w[:3]]
        ex = st.get("extras") or {}
        est = [ex.get(f"estimated_tcp_wrench_{i}") for i in range(3)]
        return [None if v is None or isnan(v) else float(v) for v in est]

    def force_magnitude(self, st: dict) -> float | None:
        f = self.force_vector(st)
        if any(v is None for v in f):
            return None
        return math.sqrt(sum(v * v for v in f))

    def data_age(self) -> float | None:
        if not self._connected:
            return None
        cell_age = self._state.get("age_s", 0.0) or 0.0
        return cell_age + (time.time() - self._last_rx)

    def is_stale(self) -> bool:
        age = self.data_age()
        return age is not None and age > self.lim.stale_s

    def status(self) -> dict:
        st = self._state
        mode = st.get("mode")
        stale = self.is_stale()
        cls = classify(self._connected, stale, mode, self.busy)
        if self.jog_on and not self.busy and cls["code"] == "ready":
            cls = {"level": "blue", "code": "teleop", "text": "Teleop: driving with the SpaceMouse",
                   "next": "Stop teleop to use the UI controls."}
        pose = st.get("tcp_pose") or []
        wrench = st.get("wrench") or []
        force = self.force_vector(st) if st else [None, None, None]
        effort = st.get("effort") or []
        g = self._gripper or {}
        return {
            "t": time.time(),
            "mock": self.s.mock,
            "read_only": self.s.read_only,
            "connected": self._connected,
            "conn_error": self._conn_error,
            "age_s": self.data_age(),
            "mode": mode,
            "moving": bool(st.get("moving")),
            "enabled": mode not in (None, "disabled") and cls["code"] not in ("estop", "protective_stop"),
            "busy": self.busy,
            "status": cls,
            "tcp_mm": [round(v * 1000, 1) for v in pose[:3]] if len(pose) >= 3 else None,
            "rpy_deg": [round(v, 1) for v in quat_to_rpy_deg(pose[3:7])] if len(pose) >= 7 else None,
            "joints_deg": [round(math.degrees(v), 1) for v in st.get("position") or [] if not isnan(v)],
            "joints_rad": [round(v, 5) for v in st.get("position") or [] if not isnan(v)],
            "joint_names": st.get("joint_names") or self.capabilities.get("joint_names") or [],
            "tcp_pose": [round(v, 6) for v in pose] if len(pose) >= 7 else None,
            "wrench_available": bool(wrench) and not all(isnan(v) for v in wrench),
            "force_est_N": [round(v, 2) if v is not None else None for v in force],
            "force_source": "F/T sensor" if bool(wrench) and not all(isnan(v) for v in wrench)
                            else "estimate from motor currents",
            "force_guard": self.guard.status(),
            "fingertip": self.fingertip.status(),
            "effort": [None if isnan(v) else round(v, 2) for v in effort] if effort else [],
            "poses": self.poses.summary(),
            "try": self.tries.live(),
            "counters": self.tries.counters(),
            "tries_recent": self.tries.recent(12),
            "steps": STEPS,
            "skill": self.skills.status(),
            "mission": self.mission.status(),
            "pick_with_model": dict(self.pick_with_model),
            "record": self._record_summary(),
            "jog": {"on": self.jog_on, "device": self._jog.get("device"), "why": self._jog.get("why"),
                    "warnings": self._jog.get("warnings") or []},
            "gripper": {
                "width_mm": round(g["width"] * 1000, 1) if isinstance(g.get("width"), (int, float)) else None,
                "grip_detected": g.get("grip_detected"),
                "busy": g.get("busy"),
            },
            "limits": {
                "max_lin_speed": self.lim.max_lin_speed,
                "default_lin_speed": self.lim.default_lin_speed,
                "max_jog_mm": self.lim.max_jog_mm,
                "max_jog_deg": self.lim.max_jog_deg,
                "z_min_mm": None if self.lim.z_min is None else round(self.lim.z_min * 1000, 1),
            },
            "cameras": {c: {"ok": v["jpg"] is not None and not v["error"], "error": v["error"],
                            "age_s": round(time.time() - v["t"], 1) if v["t"] else None}
                        for c, v in self._cams.items()},
            "camera_labels": self.s.camera_labels,
            "vision": self.vision.status() if self.vision else None,
            "last_error": self.last_error,
            "last_result": self.last_result,
            "actions": list(self.actions)[-12:],
        }

    def _record_summary(self) -> dict:
        r = (self._rec or {}).get("recorder") or {}
        u = (self._rec or {}).get("uploads") or {}
        return {"available": bool(self._rec), "recording": bool(r.get("recording")), "episode": r.get("episode"),
                "task": r.get("task"), "seconds": r.get("seconds"), "last": r.get("last"),
                "free_gb": r.get("free_gb"), "upload_queue": u.get("queue"), "upload_error": u.get("error")}

    # ------------------------------------------------------------------ port vision (sends nothing to the robot)
    def _need_vision(self):
        if not self.vision:
            raise Refused("No overhead camera (cam2) on this cell.")
        return self.vision

    def vision_teach(self, who: str, name: str, u, v) -> dict:
        try:
            res = self._need_vision().teach_port(name, float(u), float(v))
        except (TypeError, ValueError) as e:
            raise Refused(str(e) or "Give the pixel position.")
        self.log(who, f"vision: teach {name}", f"score {res.get('score', 0):.2f}" if res else "taught")
        return res

    def vision_delete(self, who: str, name: str) -> bool:
        ok = self._need_vision().delete_port(name)
        self.log(who, f"vision: forget {name}", "ok" if ok else "not taught")
        return ok

    def vision_add_point(self, who: str, u, v) -> dict:
        if not self._connected or self.is_stale():
            raise Refused("No fresh robot data: the tool position is needed for this point.")
        if self.busy or self._state.get("moving"):
            raise Refused("Wait until the arm stands still, then click the tool tip.")
        try:
            res = self._need_vision().add_point(float(u), float(v), self._state.get("tcp_pose"))
        except (TypeError, ValueError) as e:
            raise Refused(str(e) or "Give the pixel position.")
        self.log(who, "vision: calibration point", f"{res['n']} points" + (f", fit {res['rms_mm']} mm" if res["ok"] else ""))
        return res

    def vision_clear(self, who: str) -> None:
        self._need_vision().clear_points()
        self.log(who, "vision: clear calibration", "ok")

    def camera_jpg(self, cam: str) -> bytes | None:
        c = self._cams.get(cam)
        return c["jpg"] if c else None

    # ------------------------------------------------------------------ logging
    def log(self, who: str, action: str, result: str, details: str = "") -> None:
        row = {"time": datetime.now().strftime("%H:%M:%S"), "who": who, "action": action, "result": result}
        self.actions.append(row)
        h = getattr(self, "history", None)
        if h and action != "force recording" and (action.startswith("force") or "push/pull" in action or action == "zero force"):
            h.event(f"{action}: {result}" + (f" ({who})" if who not in ("system", "force guard") else ""))
        new = not self._log_path.exists()
        with self._log_path.open("a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["timestamp", "who", "action", "result", "details", "mock"])
            w.writerow([datetime.now().isoformat(timespec="milliseconds"), who, action, result, details, self.s.mock])

    # ------------------------------------------------------------------ guards
    def _guard_motion(self, need_ready: bool = True) -> None:
        if not self._connected:
            raise Refused("No connection to the cell.")
        if self.is_stale():
            raise Refused("Robot data is stale: motion blocked.")
        if self._busy:
            raise Refused(f"Robot is busy: {self.busy}.")
        if self.jog_on:
            raise Refused("Teleop is on: stop teleop first.")
        code = classify(True, False, self._state.get("mode"), None)["code"]
        if code in ("estop", "protective_stop"):
            raise Refused("Stopped: press Recover first.")
        if need_ready and code == "disabled":
            raise Refused("Motors are off: press Enable first.")
        if need_ready and code == "freedrive":
            raise Refused("Freedrive is on: turn it off first.")

    READ_ONLY_MSG = "Monitor mode: read-only. Restart without --monitor to control the robot."

    def _deny_if_read_only(self) -> None:
        if self.s.read_only:
            raise Refused(self.READ_ONLY_MSG)

    def _on_force_trip(self, trip: dict) -> None:
        stopped = trip["stopped"]
        self.log("force guard", f"{ForceGuard.text(trip)} in {trip['step']}", "arm stopped" if stopped else "error")
        if not stopped:
            self.last_error = {"text": "Force limit, but STOP could not reach the cell → use the e-stop!",
                               "details": ForceGuard.text(trip), "time": time.time()}

    # The motor-current estimate has a pose-dependent offset (gravity / payload model): after the arm has moved far
    # (teleop, freedrive, a run) the old zero can be off by 100 N, and the first jog trips at once. The fingertip
    # sensors measure the real force on the gripped part, so when they show no push/pull AND the arm is clearly
    # somewhere else than at the last zero, a new zero is safe. Small jogs near the zero keep it (a cable that gets
    # tighter bit by bit must still reach the limit), and without fingertip data nothing changes.
    REZERO_MOVE_M = 0.05
    REZERO_ROT_DEG = 10.0
    FT_FREE_N = 2.0

    def _rezero_if_moved_and_free(self) -> None:
        g, ft = self.guard, self.fingertip
        try:
            if not ft.available():
                return
            pp = ft.push_pull()
            if pp is None or abs(pp) > self.FT_FREE_N:
                return
            pose, zp = self.cell.state().get("tcp_pose"), g.zero_pose
            if not pose:
                return
            if zp:
                moved = math.dist(pose[:3], zp[:3])
                dot = min(1.0, abs(sum(a * b for a, b in zip(pose[3:7], zp[3:7]))))
                turned = math.degrees(2 * math.acos(dot))
                if moved < self.REZERO_MOVE_M and turned < self.REZERO_ROT_DEG:
                    return
            before = g.contact
            g.tare()
            self.log("system", "force zero (auto)",
                     f"arm moved since the last zero, fingertips free ({pp:+.1f} N); estimate was {before or 0:.0f} N")
        except Exception:  # noqa: BLE001  (no auto zero is the safe default)
            return

    def _guarded(self, fn, step: str):
        """Run one manual motion with the force guard on."""
        g = self.guard
        self._rezero_if_moved_and_free()
        g.begin(step)
        try:
            res = fn()
        except Exception as e:  # noqa: BLE001
            trip = g.take_trip()
            if trip:
                raise CellError(ForceGuard.text(trip)) from e
            raise
        finally:
            g.end()
        trip = g.take_trip()
        if trip:
            raise CellError(ForceGuard.text(trip))
        return res

    # ------------------------------------------------------------------ measured push/pull limits + history
    def _measured_push_pull(self) -> float | None:
        ft = getattr(self, "fingertip", None)
        return ft.push_pull() if ft is not None and ft.available() else None

    def _history_sample(self) -> dict:
        ft, g = self.fingertip, self._gripper or {}
        ok = ft.available()
        pp, grip = (ft.push_pull(), ft.grip()) if ok else (None, None)
        w = g.get("width")
        pose = (self._state or {}).get("tcp_pose") or []
        xyz = [round(v * 1000, 2) for v in pose[:3]] if len(pose) >= 3 else [None, None, None]
        return {"push_pull_n": None if pp is None else round(pp, 2), "grip_n": None if grip is None else round(grip, 1),
                "contact_n": None if self.guard.contact is None else round(self.guard.contact, 1),
                "gripper_mm": round(w * 1000, 1) if isinstance(w, (int, float)) else None,
                "x_mm": xyz[0], "y_mm": xyz[1], "z_mm": xyz[2],
                "action": self.busy or ("teleop" if self.jog_on else "")}

    def set_pp_limits(self, who: str, push, pull) -> dict:
        from .force_guard import PP_MAX_N, PP_MIN_N
        try:
            push, pull = float(push), float(pull)
        except (TypeError, ValueError):
            raise Refused("Give both limits in N.")
        for name, v in (("Push", push), ("Pull", pull)):
            if not PP_MIN_N <= v <= PP_MAX_N:    # also refuses nan
                raise Refused(f"{name} limit must be {PP_MIN_N:.0f} to {PP_MAX_N:.0f} N.")
        if self._busy:
            raise Refused(f"Robot is busy: {self.busy}. Change the limits when it has stopped.")
        self.lim.push_stop_n, self.lim.pull_stop_n = round(push, 1), round(pull, 1)
        self.lim.save()
        self.log(who, "force limits push/pull", f"push {push:.0f} N, pull {pull:.0f} N")
        return {"push": self.lim.push_stop_n, "pull": self.lim.pull_stop_n}

    def history_start(self, who: str) -> dict:
        try:
            res = self.history.start()
        except ValueError as e:
            raise Refused(str(e))
        self.log(who, "force recording", f"started {res['id']}")
        return res

    def history_stop(self, who: str) -> dict:
        try:
            res = self.history.stop()
        except ValueError as e:
            raise Refused(str(e))
        self.log(who, "force recording", f"stopped {res['id']}: {res['rows']} rows, {res['seconds']} s")
        return res

    def history_delete(self, who: str, rid: str) -> bool:
        try:
            ok = self.history.delete(rid)
        except ValueError as e:
            raise Refused(str(e))
        if not ok:
            raise Refused("No such recording.")
        self.log(who, "force recording", f"deleted {rid}")
        return ok

    def zero_force(self, who: str) -> None:
        """Current force = zero. Sends nothing to the robot, so it also works in monitor mode."""
        if self._busy:
            raise Refused(f"Robot is busy: {self.busy}. Zero the force when it has stopped, in free air.")
        if self.guard.last is None:
            raise Refused("No force data from the robot.")
        try:
            self.guard.tare()
        except Exception as e:  # noqa: BLE001
            raise Refused(plain_error(e))
        self.log(who, "zero force", "ok")

    def set_force_limit(self, who: str, step: str, newton: float) -> float:
        if step not in self.lim.force_stop_n:
            raise Refused(f"Unknown step {step}.")
        if not MIN_LIMIT_N <= newton <= MAX_LIMIT_N:  # also refuses nan
            raise Refused(f"Force limit must be {MIN_LIMIT_N:.0f} to {MAX_LIMIT_N:.0f} N.")
        if self._busy:
            raise Refused(f"Robot is busy: {self.busy}. Change the limit when it has stopped.")
        self.lim.force_stop_n[step] = float(newton)
        self.lim.save()
        self.log(who, f"force limit {step}", f"{newton:.0f} N")
        return float(newton)

    def _submit(self, who: str, label: str, fn, motion: bool = True, step: str | None = "default",
                over: threading.Event | None = None) -> None:
        """Run fn on the single motion worker. Returns at once; result/error land in status."""
        self._deny_if_read_only()  # the real guard: nothing reaches the cell in monitor mode
        with self._busy_lock:
            if self._busy:
                raise Refused(f"Robot is busy: {self._busy}.")
            self._busy = label
        self.log(who, label, "started")

        def run():
            try:
                res = self._guarded(fn, step) if motion and step else fn()
                peak = f"done, peak force {self.guard.peak:.0f} N" if motion and step else "done"
                self.last_result = {"text": f"{label}: {peak}", "time": time.time()}
                self.last_error = None
                self.log(who, label, peak, str(res)[:200])
            except Exception as e:  # noqa: BLE001
                stopped_by_user = "stopped" in str(e).lower()
                if motion and not stopped_by_user:
                    try:
                        self.cell.stop()
                    except Exception:  # noqa: BLE001
                        pass
                self.last_error = {"text": plain_error(e), "details": f"{type(e).__name__}: {e}", "time": time.time()}
                self.log(who, label, "error", f"{type(e).__name__}: {e}")
            finally:
                self._busy = None
                if over:
                    over.set()

        self._worker.submit(run)

    def _clamp_lin(self, speed: float | None) -> float:
        v = self.lim.default_lin_speed if not speed else float(speed)
        return max(0.001, min(v, self.lim.max_lin_speed))

    def _check_z(self, pose) -> None:
        if self.lim.z_min is not None and pose[2] < self.lim.z_min:
            raise Refused(f"Target z {pose[2]*1000:.1f} mm is below the floor ({self.lim.z_min*1000:.1f} mm).")

    # ------------------------------------------------------------------ actions
    def stop(self, who: str) -> str:
        """Never refused, never queued. Stops the arm, a running skill and teleop."""
        self.mission.stop()
        if self.skills.running:
            self.skills.cancel.set()
        if self.jog_on:
            try:
                self.cell.jog_stop()
                self._jog["on"] = False
            except Exception:  # noqa: BLE001
                pass
        try:
            res = self.cell.stop()
            self.log(who, "STOP", "sent", str(res))
            self.last_result = {"text": "STOP sent", "time": time.time()}
            return "STOP sent"
        except Exception as e:  # noqa: BLE001
            self.log(who, "STOP", "error", f"{type(e).__name__}: {e}")
            self.last_error = {"text": "STOP could not reach the cell → use the e-stop!",
                               "details": f"{type(e).__name__}: {e}", "time": time.time()}
            raise Refused("STOP could not reach the cell → use the e-stop!")

    def jog(self, who: str, axis: str, step: float, speed: float | None = None) -> None:
        """axis x|y|z with step in mm, rx|ry|rz with step in degrees."""
        self._guard_motion()
        if axis in ("x", "y", "z"):
            if abs(step) > self.lim.max_jog_mm:
                raise Refused(f"Jog step limited to {self.lim.max_jog_mm:.0f} mm.")
            delta = step / 1000.0
            label = f"jog {'+' if step > 0 else '−'}{axis.upper()} {abs(step):g} mm"
        elif axis in ("rx", "ry", "rz"):
            if abs(step) > self.lim.max_jog_deg:
                raise Refused(f"Rotation step limited to {self.lim.max_jog_deg:.0f}°.")
            delta = math.radians(step)
            label = f"jog {'+' if step > 0 else '−'}{axis.upper()} {abs(step):g}°"
        else:
            raise Refused(f"Unknown axis {axis}.")
        pose = self._state.get("tcp_pose")
        if not pose or any(isnan(v) for v in pose):
            raise Refused("No valid tool pose from the robot.")
        target = jog_pose(pose, axis, delta)
        self._check_z(target)
        v = self._clamp_lin(speed)
        self._submit(who, label, lambda: self.cell.move_l(target, speed=v))

    def check_target(self, pose) -> dict:
        """Checks for a Remote-tab target, without moving: distance, rotation, z floor, valid numbers.
        Returns {"ok", "reasons": [...], "distance_mm", "rotation_deg", "pose"} (pose normalised)."""
        reasons = []
        try:
            p = [float(v) for v in pose]
        except (TypeError, ValueError):
            return {"ok": False, "reasons": ["Target is not a pose."], "distance_mm": None, "rotation_deg": None}
        if len(p) != 7 or any(math.isnan(v) or math.isinf(v) for v in p):
            return {"ok": False, "reasons": ["Target is not a pose."], "distance_mm": None, "rotation_deg": None}
        n = math.sqrt(sum(v * v for v in p[3:])) or 1.0
        p[3:] = [v / n for v in p[3:]]
        cur = self._state.get("tcp_pose")
        if not cur or any(isnan(v) for v in cur):
            return {"ok": False, "reasons": ["No valid tool pose from the robot."], "distance_mm": None,
                    "rotation_deg": None, "pose": p}
        dist = math.dist(cur[:3], p[:3]) * 1000
        dot = abs(sum(a * b for a, b in zip(cur[3:7], p[3:7])))
        rot = math.degrees(2 * math.acos(min(1.0, dot)))
        if dist > self.lim.max_remote_mm:
            reasons.append(f"Too far: {dist:.0f} mm (max {self.lim.max_remote_mm:.0f} mm per Go).")
        if rot > self.lim.max_remote_deg:
            reasons.append(f"Turns too much: {rot:.0f}° (max {self.lim.max_remote_deg:.0f}° per Go).")
        if self.lim.z_min is not None and p[2] < self.lim.z_min:
            reasons.append(f"Below the floor: z {p[2]*1000:.0f} mm < {self.lim.z_min*1000:.0f} mm.")
        if dist < 0.5 and rot < 0.5:
            reasons.append("Target is where the tool already is.")
        return {"ok": not reasons, "reasons": reasons, "distance_mm": round(dist, 1), "rotation_deg": round(rot, 1),
                "pose": p}

    def move_to_target(self, who: str, pose, speed: float | None = None) -> dict:
        """Remote tab "Go": straight move to a dragged target, after the same checks the preview shows."""
        self._guard_motion()
        chk = self.check_target(pose)
        if not chk["ok"]:
            raise Refused(chk["reasons"][0])
        p = chk["pose"]
        v = self._clamp_lin(speed)
        label = f"remote go {chk['distance_mm']:.0f} mm" + (f", {chk['rotation_deg']:.0f}°" if chk["rotation_deg"] >= 1 else "")
        self._submit(who, label, lambda: self.cell.move_l(p, speed=v))
        return chk

    def gripper(self, who: str, action: str, width_mm: float | None = None, force_n: float | None = None) -> None:
        self._guard_motion(need_ready=False)
        self.grips.clear()   # moved by hand: how the plug is held is not known any more
        if action == "open":
            self._submit(who, "gripper open", self.cell.gripper_open)
        elif action == "close":
            self._submit(who, "gripper close", self.cell.gripper_close)
        elif action == "move":
            if width_mm is None:
                raise Refused("Give a width in mm.")
            w = max(0.0, min(100.0, float(width_mm))) / 1000.0
            f = max(3.0, min(40.0, float(force_n or 10.0)))  # RG2-FT: 3-40 N
            self._submit(who, f"gripper to {w*1000:.0f} mm @ {f:.0f} N", lambda: self.cell.gripper_move(w, f))
        else:
            raise Refused(f"Unknown gripper action {action}.")

    def recover(self, who: str) -> None:
        if not self._connected:
            raise Refused("No connection to the cell.")
        if self._busy:
            raise Refused(f"Robot is busy: {self._busy}.")
        self.tries.add_recovery()  # counted for the running try (if any)
        self._submit(who, "recover", self.cell.recover, motion=False)

    # ------------------------------------------------------------------ poses (Teach)
    def save_pose(self, who: str, name: str) -> dict:
        if not self._connected or self.is_stale():
            raise Refused("No fresh robot data: cannot save a pose.")
        if self._busy:
            raise Refused(f"Robot is busy: {self._busy}. Save when it has stopped.")
        st = self._state
        try:
            entry = self.poses.save(name, st.get("position") or [], st.get("tcp_pose") or [], who)
        except ValueError as e:
            raise Refused(str(e))
        t = entry["tcp_pose"]
        self.log(who, f"save pose {name}", f"x {t[0]*1000:.1f} y {t[1]*1000:.1f} z {t[2]*1000:.1f} mm")
        return entry

    def delete_pose(self, who: str, name: str) -> None:
        if not self.poses.delete(name):
            raise Refused(f"No pose named {name}.")
        self.log(who, f"delete pose {name}", "ok")

    def pose_preview(self, name: str) -> dict:
        """What a go-to would do: shown in the confirmation dialog."""
        p = self.poses.get(name)
        if not p:
            raise Refused(f"No pose named {name}.")
        cur_j = self._state.get("position") or []
        cur_t = self._state.get("tcp_pose") or []
        max_deg = (max(abs(math.degrees(a - b)) for a, b in zip(p["joints"], cur_j))
                   if len(cur_j) == len(p["joints"]) and not any(isnan(v) for v in cur_j) else None)
        dist_mm = (math.dist(p["tcp_pose"][:3], cur_t[:3]) * 1000
                   if len(cur_t) >= 3 and not any(isnan(v) for v in cur_t[:3]) else None)
        speed = min(self.lim.max_joint_speed, 0.1)
        return {"name": name, "max_joint_deg": None if max_deg is None else round(max_deg, 1),
                "distance_mm": None if dist_mm is None else round(dist_mm, 1),
                "speed_deg_s": round(math.degrees(speed), 1),
                "est_time_s": None if max_deg is None else round(math.radians(max_deg) / speed + 0.5, 1),
                "target_mm": [round(v * 1000, 1) for v in p["tcp_pose"][:3]]}

    def go_to_pose(self, who: str, name: str, speed: float | None = None) -> None:
        """Joint move to a taught pose, slow. The UI confirms first (pose_preview)."""
        self._guard_motion()
        p = self.poses.get(name)
        if not p:
            raise Refused(f"No pose named {name}.")
        joints = p["joints"]
        names = self.capabilities.get("joint_names") or []
        if names and len(joints) != len(names):
            raise Refused(f"Pose {name} has {len(joints)} joints, the robot {len(names)}: re-teach it.")
        self._check_z(p["tcp_pose"])
        v = max(0.01, min(float(speed or self.lim.max_joint_speed), self.lim.max_joint_speed))
        self._submit(who, f"go to {name}", lambda: self.cell.move_j(joints, speed=v), step="transfer")

    # ------------------------------------------------------------------ skills
    def make_model(self, end: str, server: str, task: str):
        if self.s.mock:
            # the mock's board is elsewhere than the real one: its own start pose, above its own plug
            self.pickup_config[end]["start_joints"] = self.poses.get(f"approach_start_{end}")["joints"]
            return self.cell.fake_model(self.pickup_config[end], self.poses.get(f"start_{end}"))
        return model_pick.Gr00tModel(self, server, task)

    def set_pickup(self, who: str, end: str, model: bool) -> None:
        if end not in self.pick_with_model:
            raise Refused("Choose cable end A or B.")
        if self._busy:
            raise Refused(f"Robot is busy: {self.busy}.")
        self.pick_with_model[end] = bool(model)
        self.log(who, f"pick-up {end}", "by the model" if model else "taught grip")

    def run_steps(self, who: str, label: str, plan: list) -> dict:
        """For the mission: returns at once. "over" is set when the arm is free again, "error" says why it failed."""
        self._guard_motion()
        job = {"over": threading.Event(), "error": ""}

        def work():
            if self.mission.stopped.is_set():     # STOP between the steps
                raise CellError("stopped by the operator")
            try:
                return self.skills.run(who, "mission", step=label, plan=plan)
            except Exception as e:
                job["error"] = str(e) or type(e).__name__
                raise
        self._submit(who, label, work, step=None, over=job["over"])
        return job

    def mission_start(self, who: str, order: list, step_mode: bool) -> None:
        if self.mission.running:
            raise Refused("The mission is running already.")
        if order not in (["A", "B"], ["A"], ["B"]):
            raise Refused("Choose A then B, only A, or only B.")
        missing = self.mission.missing(order)
        if missing:
            raise Refused("Teach these poses first: " + ", ".join(missing))
        self._deny_if_read_only()
        self._guard_motion()
        self.mission.start(who, order, step_mode)

    def mission_decide(self, who: str, what: str) -> None:
        if not self.mission.decide(what):
            raise Refused("The mission does not wait for that now.")
        self.log(who, f"mission: {what}", "ok")

    def run_skill(self, who: str, kind: str, end: str | None = None, step: str | None = None) -> None:
        if self.mission.running and kind != "step":
            raise Refused("The mission is running: end it first.")
        if kind not in ("full", "end", "step"):
            raise Refused(f"Unknown run type {kind}.")
        if kind != "full" and end not in ("A", "B"):
            raise Refused("Choose cable end A or B.")
        if kind == "step" and step not in SKILL_STEPS:
            raise Refused(f"Unknown step {step}.")
        self._guard_motion()
        label = {"full": "full run", "end": f"end {end}: all steps"}.get(kind, f"skill {step} {end}")
        self._submit(who, label, lambda: self.skills.run(who, kind, end, step),
                     step=None)  # the runner arms the guard itself, per step

    # ------------------------------------------------------------------ recording + teleop
    def _quick(self, who: str, label: str, fn):
        self._deny_if_read_only()
        if not self._connected:
            raise Refused("No connection to the cell.")
        try:
            res = fn()
        except CellError as e:
            self.log(who, label, "error", f"{type(e).__name__}: {e}")
            raise Refused(plain_error(e))
        self.log(who, label, "ok", str(res)[:200])
        self._poll_slow()
        return res

    def record_start(self, who: str, task: str) -> str:
        task = (task or "").strip()
        if not task:
            raise Refused("Describe the task first (e.g. insert SC end B into port B).")
        return self._quick(who, f"record start: {task[:40]}", lambda: self.cell.record_start(task[:1000]))

    def record_stop(self, who: str, outcome: str) -> str:
        if outcome == "discard":
            return self._quick(who, "record discard", lambda: self.cell.record_stop(keep=False))
        score = 1.0 if outcome == "success" else 0.0
        return self._quick(who, f"record stop ({outcome})",
                           lambda: self.cell.record_stop(keep=True, outcome=outcome, score=score))

    def jog_start(self, who: str, gripper_force: float | None = None) -> str:
        self._guard_motion()
        f = None if gripper_force is None else max(3.0, min(40.0, float(gripper_force)))
        res = self._quick(who, "teleop on", lambda: self.cell.jog_start(gripper_force=f))
        try:
            self.guard.tare()  # display only: the guard does not stop teleop
        except Exception:  # noqa: BLE001  (teleop is on already: the zero can be set with the button)
            pass
        return res

    def jog_stop(self, who: str) -> str:
        return self._quick(who, "teleop off", self.cell.jog_stop)

    # ------------------------------------------------------------------ tries (Log)
    def tare_fingertip_quiet(self) -> None:
        """Zero push/pull if fingertip data is there; silently skipped otherwise (used at try/step starts)."""
        try:
            if self.fingertip.available():
                self.fingertip.tare()
        except ValueError:
            pass

    def zero_fingertip(self, who: str) -> None:
        """Push/pull = 0 now (part held, not pushed or pulled). Sends nothing to the robot."""
        try:
            self.fingertip.tare()
        except ValueError as e:
            raise Refused(str(e))
        self.log(who, "zero push/pull", "ok")

    def flip_fingertip(self, who: str) -> dict:
        """Invert push/pull (a known push read as pull). Sends nothing to the robot."""
        res = self.fingertip.flip(f"flipped by {who}: a push showed as pull")
        self.log(who, "flip push/pull direction", f"left {res['left']} right {res['right']}")
        return res

    def calibrate_fingertip(self, who: str) -> dict:
        """Someone pulls the gripped cable by hand for 3 s; sends nothing to the robot."""
        if not self.fingertip.available():
            raise Refused("No fingertip data from the gripper.")
        try:
            res = self.fingertip.calibrate()
        except ValueError as e:
            raise Refused(str(e))
        self.log(who, "calibrate push/pull", json.dumps(res))
        return res

    def try_start(self, who: str, label: str = "manual") -> None:
        try:
            self.tries.start(who, label)
        except ValueError as e:
            raise Refused(str(e))
        self.tare_fingertip_quiet()
        self.log(who, f"try start ({label})", "ok")

    def try_step(self, who: str, step: str) -> None:
        if not self.tries.current:
            raise Refused("No try is running: press Start try.")
        self.tries.step(step)
        self.log(who, f"try step {step}", "ok")

    def try_end(self, who: str, success: bool, note: str = "") -> dict:
        try:
            row = self.tries.end(success, note)
        except ValueError as e:
            raise Refused(str(e))
        self.log(who, "try end", "success" if success else "failure",
                 f"{row['duration_s']} s, step {row['step_reached']}, peak {row['peak_force_n']} N")
        return row

    def enable(self, who: str, on: bool = True) -> None:
        if not self._connected:
            raise Refused("No connection to the cell.")
        if self._busy:
            raise Refused(f"Robot is busy: {self._busy}.")
        self._submit(who, "enable" if on else "disable", lambda: self.cell.enable(on), motion=False)

    def freedrive(self, who: str, on: bool) -> None:
        self._guard_motion(need_ready=on)
        self._submit(who, "freedrive on" if on else "freedrive off", lambda: self.cell.freedrive(on), motion=False)

    def set_z_floor_here(self, who: str, margin_mm: float = 0.0) -> float:
        pose = self._state.get("tcp_pose")
        if not pose or isnan(pose[2]):
            raise Refused("No valid tool pose from the robot.")
        self.lim.z_min = pose[2] - margin_mm / 1000.0
        self.lim.save()
        self.log(who, "set z floor", f"{self.lim.z_min*1000:.1f} mm")
        return self.lim.z_min

    def clear_z_floor(self, who: str) -> None:
        self.lim.z_min = None
        self.lim.save()
        self.log(who, "clear z floor", "ok")

    def snapshot(self, who: str, cam: str) -> str:
        jpg = self.camera_jpg(cam)
        if not jpg:
            raise Refused(f"No image from {cam} yet.")
        SNAP_DIR.mkdir(parents=True, exist_ok=True)
        path = SNAP_DIR / f"{cam}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
        path.write_bytes(jpg)
        self.log(who, f"snapshot {cam}", str(path.name))
        return path.name

    def shutdown(self):
        if self._busy:  # never leave a move running when the UI quits
            try:
                self.cell.stop()
                self.log("system", "STOP on shutdown", "sent")
            except Exception:  # noqa: BLE001
                pass
        self._running = False
        self.guard.shutdown()
        self.history.shutdown()
        if self.vision:
            self.vision.shutdown()
        self.fingertip.shutdown()
        self._worker.shutdown(wait=False, cancel_futures=True)
