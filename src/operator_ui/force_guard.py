"""ForceGuard: stops the arm when the contact force goes over a limit (stuck cable, jammed plug).

How it works
- The force is compared with a ZERO taken in free air (tare), because the estimate has a steady offset.
  "Contact" below always means: distance between the current force and that zero, in N.
- While the UI moves the arm, the force is read ~25x per second. Above the limit for TRIP_S -> cell.stop().
  Above WARN_AT of the limit -> yellow, nothing is stopped.
- Limits are per step (configs/limits.json, "force_stop_n"): an insert may push less than an extract may pull.
- MEASURED push/pull (RG2-FT fingertips, when available): its own two limits (push_stop_n / pull_stop_n), checked
  in the same loop during every motion except the skill steps, which have their own fingertip limits
  ("fingertip ..." in force_stop_n; pulling a plug out needs more than a jog may). Above one for TRIP_S -> the same stop. This is the accurate guard for the
  gripped part; the motor-current estimate stays as the backup (it also sees the arm body).
- The path of the current motion is remembered, so a skill can back off the way it came (any direction).

What it does NOT do
- It never replaces the e-stop, and it only stops motions started by THIS UI. Teleop and other programs
  (run_policy.py has its own --max-force) are only displayed.
- The cell gives an ESTIMATE from motor currents. It is noisy and changes with fast moves and tool rotation,
  so the limits must be tuned on the real arm.
"""

from __future__ import annotations

import math
import threading
import time

WARN_AT = 0.7            # yellow from 70 % of the limit
TRIP_S = 0.1             # the force must stay above the limit this long: one noisy sample does not stop the arm
TRIP_SAMPLES = 3
FREE_N = 5.0             # below this a skill step may take a new zero by itself
ESCAPE_MARGIN_N = 5.0    # a motion that STARTS above the limit may go on unless it adds this much: needed to back out
PERIOD_S = 0.04
MIN_LIMIT_N, MAX_LIMIT_N = 5.0, 150.0
PP_MIN_N, PP_MAX_N = 5.0, 50.0   # editable range of the measured push / pull limits


class ForceGuard:
    def __init__(self, limits: dict, read_state, force_vector, stop, on_trip, measured=None, pp_limits=None):
        self.limits = limits                # {"default": 30, "insert": 15, ...}: shared with Limits, saved there
        self._measured = measured           # () -> measured push(+)/pull(-) in N, or None (no fingertip data)
        self.pp_limits = pp_limits          # object with push_stop_n / pull_stop_n (the Limits)
        self.pp: float | None = None
        self._pp_over: list[float] = []
        self._start_pp = 0.0
        self._read_state, self._force_vector = read_state, force_vector
        self._stop, self._on_trip = stop, on_trip
        self._lock = threading.RLock()      # held during a trip INCLUDING the stop call, see take_trip()
        self.zero: list[float] | None = None
        self.zero_pose: list[float] | None = None   # where the zero was taken: the estimate's offset depends on the pose
        self.last: list[float] | None = None
        self.contact: float | None = None
        self.armed = False
        self.step = "default"
        self.trip: dict | None = None       # waiting to be handled by whoever runs the motion
        self.last_trip: dict | None = None  # for the display
        self.trips = 0
        self.touch = None                   # () -> N at the fingertips: a second, measured limit (tap_search.py)
        self.touch_limit = 30.0
        self._start_touch, self._touched = 0.0, 0
        self._start_contact = 0.0
        self.peak = 0.0                     # highest contact of the current motion or step
        self._over: list[float] = []
        self._path: list[list[float]] = []
        self._running = True
        threading.Thread(target=self._loop, name="force-guard", daemon=True).start()

    # ----- limits
    def limit(self, step: str | None = None) -> float:
        v = float(self.limits.get(step or self.step) or self.limits.get("default") or 30.0)
        return max(MIN_LIMIT_N, min(v, MAX_LIMIT_N))

    # ----- sampling
    def _loop(self):
        while self._running:
            if self.armed:
                try:
                    self.sample(self._read_state())
                except Exception:  # noqa: BLE001  (a lost link is handled by the state poll and the motion itself)
                    pass
            time.sleep(PERIOD_S)

    def sample(self, st: dict) -> None:
        """One force reading. Called by the guard's own loop during motions and by the state poll otherwise."""
        f = self._force_vector(st)
        with self._lock:
            if any(v is None for v in f):
                self.last = self.contact = None
                return
            self.last = f
            if self.zero is None:
                self.zero = list(f)
                self.zero_pose = st.get("tcp_pose")
            self.contact = math.dist(f, self.zero)
            if not self.armed or self.trip:
                return
            self.peak = max(self.peak, self.contact)
            pose = st.get("tcp_pose")
            if pose and (not self._path or math.dist(pose[:3], self._path[-1][:3]) > 0.0002):
                self._path.append(list(pose))
            tip = self.touch() if self.touch else 0.0
            if tip > max(self.touch_limit, self._start_touch + ESCAPE_MARGIN_N if self._start_touch > self.touch_limit else 0.0):
                self._touched += 1
                if self._touched >= 2:
                    self.fire(kind="fingertips", value=tip, limit=self.touch_limit)
                    return
            else:
                self._touched = 0
            if self._check_measured():
                return
            limit = self.limit()
            backing_out = self._start_contact > limit and self.contact <= self._start_contact + ESCAPE_MARGIN_N
            if self.contact <= limit or backing_out:
                self._over = []
                return
            now = time.monotonic()
            self._over.append(now)
            if len(self._over) >= TRIP_SAMPLES and now - self._over[0] >= TRIP_S:
                self.fire()

    def read_measured(self) -> float | None:
        if not self._measured:
            return None
        try:
            v = self._measured()
        except Exception:  # noqa: BLE001
            v = None
        return None if v is None or math.isnan(v) else float(v)

    def _check_measured(self) -> bool:
        """Measured push/pull against its own limits. True = it stopped the arm."""
        if not self.pp_limits or self.touch or self.step == "carry":   # a skill step watches with its own limits
            self._pp_over = []
            return False
        v = self.pp = self.read_measured()
        if v is None:
            self._pp_over = []
            return False
        if v >= 0:
            kind, lim, mag, start = "push", float(self.pp_limits.push_stop_n), v, max(0.0, self._start_pp)
        else:
            kind, lim, mag, start = "pull", float(self.pp_limits.pull_stop_n), -v, max(0.0, -self._start_pp)
        backing_out = start > lim and mag <= start + ESCAPE_MARGIN_N   # started above it: may move away from it
        if mag <= lim or backing_out:
            self._pp_over = []
            return False
        now = time.monotonic()
        self._pp_over.append(now)
        if len(self._pp_over) >= TRIP_SAMPLES and now - self._pp_over[0] >= TRIP_S:
            self.fire(kind=kind, value=mag, limit=lim)
            return True
        return False

    def fire(self, contact: float | None = None, kind: str = "contact", value: float | None = None,
             limit: float | None = None) -> None:
        """Stop the arm now and remember why. Also used by a skill that measured the force itself.
        kind: "contact" (motor-current estimate), "push" / "pull" (measured, the limits set in the UI) or
        "fingertips" (measured, the limit of the running skill step)."""
        with self._lock:
            if self.trip:
                return
            if kind == "contact":
                limit = self.limit()
                self.contact = self.contact if contact is None else contact
                value = self.contact or 0.0
            self.trips += 1
            self.trip = {"contact_n": round(value or 0.0, 1), "limit_n": limit, "step": self.step, "kind": kind,
                         "sensor": "estimate" if kind == "contact" else "fingertips",
                         "time": time.time(), "stopped": False}
            self.last_trip = self.trip
            for _ in range(3):
                try:
                    self._stop()
                    self.trip["stopped"] = True
                    break
                except Exception:  # noqa: BLE001
                    time.sleep(0.05)
            self._on_trip(self.trip)

    # ----- used by whoever moves the arm
    def tare(self) -> None:
        """Current force = zero. Only in free air. Reads the force anew: the last value may be from before."""
        st = self._read_state()
        with self._lock:
            self.sample(st)
            if self.last:
                self.zero, self.contact = list(self.last), 0.0
                self.zero_pose = st.get("tcp_pose")

    def tare_if_free(self) -> None:
        """For skill steps that start in free air: zero only if nothing is pressing or pulling already.
        Manual moves never zero by themselves: many small jogs would each hide the force of the one before,
        and a cable that gets tighter bit by bit would never reach the limit."""
        self.sample(self._read_state())
        with self._lock:
            if self.contact is not None and self.contact <= FREE_N:
                self.tare()

    def begin(self, step: str, new_path: bool = True) -> None:
        """Arm the guard for a motion (or for one skill step)."""
        with self._lock:
            self.step = step
            self.trip = None
            self._over = []
            self._pp_over = []
            self._start_contact = self.contact or 0.0
            self._start_touch, self._touched = self.touch() if self.touch else 0.0, 0
            if self._start_touch > MAX_LIMIT_N:     # no real value: the fingertips don't answer
                self._start_touch = 0.0
            self.peak = self._start_contact
            self._start_pp = self.read_measured() or 0.0
            if new_path:
                self._path = []
            self.armed = True

    def end(self) -> None:
        with self._lock:
            self.armed = False
            self.step = "default"

    def take_trip(self) -> dict | None:
        """The trip that ended the last motion, or None. Waits until the stop call is finished: a late stop
        would otherwise hit the back-off move that follows."""
        with self._lock:
            t, self.trip = self.trip, None
            self._over = []
            return t

    def path_back(self, dist_m: float) -> list[float] | None:
        """A pose about dist_m back on the path of the current step (its first pose if the path is shorter)."""
        with self._lock:
            if len(self._path) < 2:
                return None
            end = self._path[-1]
            for p in reversed(self._path):
                if math.dist(p[:3], end[:3]) >= dist_m:
                    return list(p)
            return list(self._path[0])

    # ----- display
    @staticmethod
    def text(trip: dict) -> str:
        kind = trip.get("kind", "contact")
        if kind == "fingertips":
            return f"force limit: {trip['contact_n']:.0f} N at the fingertips (max {trip['limit_n']:.0f} N)"
        if kind in ("push", "pull"):
            return f"force limit: {kind} {trip['contact_n']:.0f} N measured (max {trip['limit_n']:.0f} N)"
        return f"force limit {trip['contact_n']:.0f} N (max {trip['limit_n']:.0f} N)"

    def status(self) -> dict:
        c, limit = self.contact, self.limit()
        level = "none" if c is None else "red" if c > limit else "yellow" if c > WARN_AT * limit else "green"
        t = self.last_trip
        return {"contact_n": None if c is None else round(c, 1), "limit_n": limit, "warn_n": round(WARN_AT * limit, 1),
                "level": level, "step": self.step, "armed": self.armed, "trips": self.trips,
                "pp_limits": None if not self.pp_limits else {"push": float(self.pp_limits.push_stop_n),
                                                               "pull": float(self.pp_limits.pull_stop_n)},
                "pp_active": self.pp_limits is not None and self.read_measured() is not None,
                "limits": {k: self.limit(k) for k in self.limits},
                "last_trip": t and {**t, "text": self.text(t), "age_s": round(time.time() - t["time"], 1)}}

    def shutdown(self) -> None:
        self._running = False
