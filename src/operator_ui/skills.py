"""Skill runner: runs the task steps as a state machine with retries and recovery, live in the UI.

Steps per cable end (A = LC end -> Port A, B = SC end -> Port B):
    locate -> grasp -> extract -> transfer -> align -> insert -> verify
Full run = all steps for end A, then for end B (End A first anchors the cable, see the approach PDF).

These are BASELINE implementations built on taught poses (Teach tab). Vision (locate/align) and the force
tug check (verify) are marked as TODO hooks: the team replaces the step functions, the runner, recovery,
logging and UI stay the same.

Every motion goes through SkillContext, which applies the same safety as the jog buttons:
speed clamp, z floor, cancel on STOP between and during moves.

Recovery policy (per step):
- StepFailed(recoverable)  -> back off up, retry (insert: next spiral offset), until max attempts
- protective stop          -> recover(), back off, retry (counted as a recovery)
- force limit (force guard) -> arm is stopped, back off the way it came, then like StepFailed
- STOP by the operator     -> abort at once, never retried
- anything else            -> abort, robot stopped, plain-language error
"""

from __future__ import annotations

import math
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

from cell_api import CellError

from . import grip, model_pick
from .force_guard import ForceGuard
from .tap_search import TapSearch, pads

STEPS = ["locate", "grasp", "extract", "transfer", "align", "insert", "verify"]


@dataclass
class SkillParams:
    approach_speed: float = 0.03       # m/s, Cartesian moves near the board
    insert_speed: float = 0.005        # m/s, guarded descent
    insert_step_mm: float = 1.0        # descent increment between force checks
    spiral_step_mm: float = 0.5        # xy offset grows by this per insert retry
    backoff_mm: float = 10.0           # retreat up before a retry
    grip_width_mm: float = 5.0         # close to this width on the connector
    grip_force_n: float = 20.0
    max_attempts: dict = None          # per step
    max_recoveries: int = 3            # protective stops per run before giving up

    def __post_init__(self):
        if self.max_attempts is None:
            self.max_attempts = {"insert": 6, "grasp": 2}

    model_tries: int = 2               # pick-up by the model: after this many failed tries the taught grip is used
    travel_z: float = 0.28             # m, the way across: over the network card and the cable plugged into it
    let_go_mm: float = 40.0            # after opening: this far back along the gripper, off the cable


class Cancelled(Exception):
    """The operator pressed STOP."""


class StepFailed(Exception):
    def __init__(self, reason: str, recoverable: bool = True):
        super().__init__(reason)
        self.reason = reason
        self.recoverable = recoverable


def spiral_offset(attempt: int, step_mm: float) -> tuple[float, float]:
    """xy offset (m) for insert attempt 1, 2, 3...: centre, then a square spiral outwards."""
    pattern = [(0, 0), (1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (-1, -1), (1, -1), (2, 0), (0, 2)]
    i, j = pattern[(attempt - 1) % len(pattern)]
    return i * step_mm / 1000.0, j * step_mm / 1000.0


class ForceLimit(StepFailed):
    """The force guard stopped the arm."""


class SkillContext:
    """What a step may do. All motion is clamped and cancellable."""

    def __init__(self, robot, runner):
        self.robot = robot
        self.cell = robot.cell
        self.runner = runner
        self.p: SkillParams = runner.params
        self.attempt = 1   # how many times this step started (any reason)
        self.step = self.end = ""
        self.told = False
        self.spiral = 1    # insert search position: advances ONLY after a jam, not after a protective stop

    # ----- guards
    def check(self):
        if self.runner.cancel.is_set():
            raise Cancelled()

    def _clamp(self, speed):
        lim = self.robot.lim.max_lin_speed
        return max(0.001, min(float(speed or self.p.approach_speed), lim))

    def _z_ok(self, pose):
        z_min = self.robot.lim.z_min
        if z_min is not None and pose[2] < z_min:
            raise StepFailed(f"target z {pose[2]*1000:.1f} mm is below the floor ({z_min*1000:.1f} mm)", False)

    # ----- reading
    def tcp(self) -> list[float]:
        st = self.cell.state()  # fresh, not the 10 Hz cache: needed right after a move
        return list(st["tcp_pose"])

    def force(self) -> list[float] | None:
        return self.robot.force_vector(self.cell.state())

    def pose(self, name: str) -> dict:
        p = self.robot.poses.get(name)
        if not p:
            raise StepFailed(f"pose {name} not taught (Teach tab)", recoverable=False)
        return p

    def plug_pose(self, name: str, end: str) -> list[float]:
        """A pose taught with the plug in hand, corrected for how the plug is held now (grip.py)."""
        pose = list(self.pose(name)["tcp_pose"])
        shift = self.robot.grips.get(end)
        return grip.corrected(pose, shift) if shift else pose

    # ----- motion
    def _guarded(self, fn):
        """Run one command; if the force guard stopped it, say so instead of "stopped"."""
        try:
            res = fn()
        except CellError:
            trip = self.robot.guard.take_trip()
            if trip and not self.runner.cancel.is_set():
                raise ForceLimit(ForceGuard.text(trip))
            raise
        trip = self.robot.guard.take_trip()
        if trip:
            raise ForceLimit(ForceGuard.text(trip))
        return res

    @contextmanager
    def by_touch(self, what: str = "carry"):
        """For every move except the insertion (tap_search.py has its own) and the model's: the sensors in the fingertips stop the arm. The motor estimate shifts by up to 100 N
        with the arm's pose, so it only counts above the limit "carry". No fingertip data: the step's own limit."""
        guard, tips = self.robot.guard, self.robot.fingertip
        rest, step = tips.shear(), guard.step
        if rest is None:
            if not self.told:
                self.event("no fingertip data: only the motor estimate watches, with the step's own limit", "recovery")
            self.told = True
            yield
            return

        def touch():
            now = tips.shear()
            return 999.0 if now is None else pads([a - b for a, b in zip(now, rest)])
        guard.touch, guard.touch_limit = touch, guard.limit(f"fingertip {what}")
        guard.begin("carry", new_path=False)
        try:
            yield
            if touch() < 3.0:
                guard.tare()       # the estimate's offset is another one here
        finally:
            guard.touch = None
            guard.step = step

    def zero_force(self):
        """Only in free air. A large change is shown: it is tool rotation, or a cable that is already pulling."""
        self.robot.guard.sample(self.cell.state())  # fresh: an old value may still contain the last contact
        c = self.robot.guard.contact or 0.0
        if c > 10.0:
            self.event(f"force zero moved by {c:.0f} N: check that nothing touches or pulls the plug")
        self.robot.guard.tare()

    def _moving(self, fn):
        """A move of the arm. The estimate jumps when the arm starts (32-82 N in free air on C-06): the fingertips decide."""
        if self.step in ("", "insert") or self.robot.guard.touch:
            return self._guarded(fn)
        with self.by_touch("extract" if self.step == "extract" else "carry"):
            return self._guarded(fn)

    def move_l(self, pose, speed=None):
        self.check()
        self._z_ok(pose)
        self._moving(lambda: self.cell.move_l(list(pose), speed=self._clamp(speed)))
        self.check()

    def go(self, name: str):
        """Joint move to a taught pose (slow)."""
        self.check()
        p = self.pose(name)
        self._z_ok(p["tcp_pose"])
        self._moving(lambda: self.cell.move_j(p["joints"], speed=min(self.robot.lim.max_joint_speed, 0.1)))
        self.check()

    def rel_z(self, dz_m: float, speed=None):
        t = self.tcp()
        t[2] += dz_m
        self.move_l(t, speed)

    def go_joints(self, joints):
        self.check()
        self._moving(lambda: self.cell.move_j(list(joints), speed=min(self.robot.lim.max_joint_speed, 0.1)))
        self.check()

    def gripper_open(self):
        self.check()
        self.robot.grips.clear()
        self._gripping(self.cell.gripper_open)

    def _gripping(self, fn):
        """The gripper moves, the arm stands: the fingertips feel the grip itself, so only the estimate's high limit."""
        guard = self.robot.guard
        step = guard.step
        if self.robot.fingertip.shear() is not None:
            guard.begin("carry", new_path=False)
        try:
            return self._guarded(fn)
        finally:
            guard.step = step

    def gripper_grip(self) -> dict:
        self.check()
        return self.close_gripper(self.p.grip_width_mm / 1000.0)

    def close_gripper(self, width_m: float) -> dict:
        """Closes; asked again when the cell reports a failure but the fingers are still open (seen on C-06)."""
        force = float(self.robot.pickup_config.get(self.end, {}).get("grip_n", self.p.grip_force_n))
        for left in (2, 1, 0):
            try:
                return self._gripping(lambda: self.cell.gripper_move(width_m, force))
            except CellError as e:
                self.check()
                if not left or (self.cell.gripper_state().get("width") or 0.0) < 0.05:
                    raise
                self.event(f"the gripper did not move ({e}) → again", "recovery")
                time.sleep(0.5)

    def event(self, text: str, kind: str = "info"):
        self.runner.event(text, kind)


# ====================================================================== the way across
TURN_MAX_DEG, SINK_MAX_M = 110.0, 0.05
_arm = None


def arm():
    """The arm's model. Good to 2.5 mm: for the way, every end position is the cell's own pose."""
    global _arm
    if _arm is None:
        from .kinematics import UF850
        _arm = UF850()
    return _arm


def _slide(joints, x, y, z):
    """Joints after a straight move without turning, in small steps as the arm goes: never another arm posture."""
    begin = arm().fk_pose(joints)
    goal = list(begin)
    for k in range(1, 17):
        goal[:3] = [b + (g - b) * k / 16 for b, g in zip(begin, (x, y, z))]
        joints, off = arm().ik(goal, joints)
        if off > 0.001:
            raise StepFailed(f"the arm can't get to X {x * 1000:.0f} Y {y * 1000:.0f} Z {z * 1000:.0f} mm that way", False)
    return joints


def travel(ctx: SkillContext, joints, tcp):
    """Straight up, across without turning, turn on the spot, straight down. Planned completely before anything moves."""
    here = ctx.tcp()
    q = list(ctx.cell.state()["position"])
    height = max(ctx.p.travel_z, here[2], tcp[2])
    x, y = arm().fk_pose(joints)[:2]
    start = arm().fk_pose(q)
    across = _slide(_slide(q, start[0], start[1], height), x, y, height)
    over = _slide(list(joints), x, y, height)
    turn = max(abs(a - b) for a, b in zip(across, over))
    lowest = min(arm().fk_pose([a + (b - a) * k / 20 for a, b in zip(across, over)])[2] for k in range(21))
    if math.degrees(turn) > TURN_MAX_DEG or lowest < height - SINK_MAX_M:
        raise StepFailed(f"the turn is too large ({math.degrees(turn):.0f}°, down to Z {lowest * 1000:.0f} mm): "
                         "go closer by hand", recoverable=False)
    ctx.event(f"up to Z {height * 1000:.0f} mm, across, turn {math.degrees(turn):.0f}°, down to Z {tcp[2] * 1000:.0f} mm")
    with ctx.by_touch():
        ctx.move_l([here[0], here[1], height, *here[3:7]])
        ctx.move_l([tcp[0], tcp[1], height, *here[3:7]])
        ctx.go_joints(over)
        ctx.move_l(list(tcp))


def pickup_pose(ctx: SkillContext, end: str) -> tuple[list[float], list[float]]:
    """Joints and tool pose where the pick-up starts: the model's own start pose, or approach_start_X."""
    if ctx.robot.pick_with_model.get(end) and not ctx.robot.s.mock:
        joints = ctx.robot.pickup_config[end]["start_joints"]
        return joints, arm().fk_pose(joints)
    p = ctx.pose(f"approach_start_{end}")
    return p["joints"], p["tcp_pose"]


def step_to_start(ctx: SkillContext, end: str):
    """From anywhere to above the holder. Next to the holder already: nothing, the grasp goes there itself."""
    joints, tcp = pickup_pose(ctx, end)
    if math.dist(tcp[:3], ctx.tcp()[:3]) < 0.12:
        return
    width = ctx.cell.gripper_state().get("width") or 0.0
    if 0.002 < width < 0.03:
        raise StepFailed(f"the gripper holds something ({width * 1000:.0f} mm): open it first", recoverable=False)
    travel(ctx, joints, tcp)


# ====================================================================== baseline steps
def step_locate(ctx: SkillContext, end: str):
    names = [f"approach_start_{end}", f"start_{end}", f"approach_port_{end}", f"port_{end}"]
    missing = [n for n in names if not ctx.robot.poses.get(n)]
    if missing:
        raise StepFailed("teach these poses first: " + ", ".join(missing), recoverable=False)
    ctx.event("using taught poses (vision not connected yet)")  # TODO: ArUco + rail constraint (PDF step 1)


def remember_grip(ctx: SkillContext, end: str, cfg: dict):
    """Is the plug in the gripper, and how? Keeps the difference to the taught grip for the moves that follow."""
    time.sleep(0.2)
    width = (ctx.cell.gripper_state().get("width") or 0.0) * 1000
    low, high = cfg["plug_width_mm"]
    if not low <= width <= high:
        ctx.gripper_open()
        raise StepFailed(f"no plug gripped: the gripper closed to {width:.0f} mm, the plug has {low:.0f}-{high:.0f} mm")
    taught, now = ctx.pose(f"start_{end}")["tcp_pose"], ctx.tcp()
    mm, deg = grip.raw_offset(taught, now)
    if mm > cfg["max_offset_mm"] or deg > cfg["max_offset_deg"]:
        ctx.gripper_open()
        raise StepFailed(f"gripped {mm:.0f} mm / {deg:.0f}° away from the taught grip")
    ctx.robot.grips[end] = shift = grip.plug_shift(taught, now)
    ctx.event(f"gripped ({width:.0f} mm wide): {grip.describe(shift)}")


def model_grasp(ctx: SkillContext, end: str, cfg: dict, server: str):
    ctx.pose(f"start_{end}")  # needed for the correction: say so before anything moves
    model = ctx.robot.make_model(end, server, cfg["task"])  # ModelUnavailable: nothing has moved
    try:
        if ctx.robot.lim.z_min is not None and model.fingertip_height(cfg["start_joints"]) < ctx.robot.lim.z_min:
            raise StepFailed("the model's start pose is below the floor", recoverable=False)
        ctx.gripper_open()
        ctx.go_joints(cfg["start_joints"])
        ctx.zero_force()
        model.plan(timeout_ms=60000)  # the first answer is the slowest: not while the servo runs
        ctx.robot.guard.begin(f"model {end}")
        drive_floor = dict(cfg, floor_m=max(cfg["floor_m"], ctx.robot.lim.z_min or 0.0))
        with ctx.by_touch():   # the estimate peaked at 65-105 N in good recordings: the fingertips decide here too
            model_pick.drive_to_plug(ctx, model, drive_floor, StepFailed)
    finally:
        model.close()
    if cfg.get("straight_down") and not ctx.robot.s.mock:  # there the model drifts sideways: back over the taught grip
        here, taught = ctx.tcp(), ctx.pose(f"start_{end}")["tcp_pose"]
        off = math.dist(here[:2], taught[:2]) * 1000
        if 1 < off <= 15:
            ctx.event(f"the model drifted {off:.0f} mm sideways: back over the plug")
            ctx.move_l([*taught[:2], *here[2:]], ctx.p.approach_speed / 3)
    mm, _ = grip.raw_offset(ctx.pose(f"start_{end}")["tcp_pose"], ctx.tcp())
    if mm > cfg["max_offset_mm"]:
        raise StepFailed(f"the model wants to close {mm:.0f} mm away from the plug")
    ctx.close_gripper(0.0)
    remember_grip(ctx, end, cfg)


def step_grasp(ctx: SkillContext, end: str):
    cfg = ctx.robot.pickup_config
    step_to_start(ctx, end)
    if ctx.robot.pick_with_model.get(end):
        if ctx.attempt <= ctx.p.model_tries:
            try:
                return model_grasp(ctx, end, cfg[end], cfg["server"])
            except model_pick.ModelUnavailable as e:
                ctx.event(f"no model: {e} → taught grip", "recovery")
            except CellError:
                raise
            except RuntimeError as e:  # it stopped answering on the way
                raise StepFailed(str(e))
        else:
            ctx.event(f"the model failed {ctx.p.model_tries} times → taught grip", "recovery")
    ctx.go(f"approach_start_{end}")
    ctx.gripper_open()
    ctx.zero_force()
    ctx.move_l(ctx.pose(f"start_{end}")["tcp_pose"], ctx.p.approach_speed / 2)
    res = ctx.gripper_grip()
    if not res.get("holding", True):
        raise StepFailed("nothing gripped")
    remember_grip(ctx, end, cfg[end])


def step_extract(ctx: SkillContext, end: str):
    ctx.robot.tare_fingertip_quiet()   # gripped, not pulled yet: the measured pull starts from here
    # Straight line back to the approach pose. The start holders are TILTED: teach approach_start_X on the
    # holder's axis, then this pulls along that axis. TODO: latch handling (LC/SFP bail, SC housing).
    goal, here = ctx.plug_pose(f"approach_start_{end}", end), ctx.tcp()
    way = [v / 1000.0 for v in ctx.robot.pickup_config[end]["pull_mm"]]
    if not ctx.robot.s.mock and math.hypot(*way) > math.dist(goal[:3], here[:3]) + 0.001:
        goal = [*(a + b for a, b in zip(here[:3], way)), *here[3:7]]    # approach_start_X is too close: as in the recordings
    ctx.event(f"pull out {math.dist(goal[:3], here[:3]) * 1000:.0f} mm")
    before = ctx.cell.gripper_state().get("width") or 0.0
    ctx.move_l(goal, ctx.p.approach_speed / 3)
    after = ctx.cell.gripper_state().get("width") or 0.0
    if abs(after - before) > 0.002:
        ctx.event(f"the plug slipped in the gripper while pulling ({before * 1000:.1f} -> {after * 1000:.1f} mm): "
                  "fine as long as the port was taught with the same slip", "recovery")


def step_transfer(ctx: SkillContext, end: str):
    """Straight up, across, turn over the port, straight down to the approach pose (or via_X, see free_pose)."""
    goal = ctx.pose(free_pose(ctx, end))
    travel(ctx, goal["joints"], goal["tcp_pose"])


def free_pose(ctx: SkillContext, end: str) -> str:
    """Where the insertion starts: approach_port_X, or via_X when the plug already is in the opening at approach_port_X
    (it lies nearer to the port than 4 mm before entry_X). The tap search must start outside."""
    poses = ctx.robot.poses
    if poses.get(f"entry_{end}") and poses.get(f"via_{end}"):
        port, entry, approach = (ctx.pose(f"{n}_{end}")["tcp_pose"][:3] for n in ("port", "entry", "approach_port"))
        if math.dist(approach, port) < math.dist(entry, port) + 0.004:
            return f"via_{end}"
    return f"approach_port_{end}"


def step_align(ctx: SkillContext, end: str):
    ctx.move_l(ctx.plug_pose(free_pose(ctx, end), end))
    shift = ctx.robot.grips.get(end)
    ctx.event(f"corrected for the grip: {grip.describe(shift)}" if shift else
              "grip unknown (plug not picked up by this UI): taught pose, not corrected")  # TODO: wrist-cam servoing (PDF step 5)


def perpendicular_offset(approach, target, attempt: int, step_mm: float) -> list[float]:
    """Spiral offset (m, xyz) in the plane PERPENDICULAR to the insertion axis approach→target.

    For a vertical port this is plain x/y. For a tilted port (SFP cage on the vertical card, tilted holders)
    a pure x/y offset would also move the plug along the axis, so the offset is built from two unit vectors
    orthogonal to the axis.
    """
    i, j = spiral_offset(attempt, step_mm)
    if i == 0 and j == 0:
        return [0.0, 0.0, 0.0]
    u, w = perpendicular_axes(approach, target)
    return [i * u[k] + j * w[k] for k in range(3)]


def perpendicular_axes(approach, target) -> tuple[list[float], list[float]]:
    """Two unit vectors across the line approach→target."""
    a = [t - s for s, t in zip(approach[:3], target[:3])]
    n = math.sqrt(sum(v * v for v in a)) or 1.0
    a = [v / n for v in a]
    # u: base x (or y if the axis runs along x) made perpendicular to the axis; for a vertical port u = +x
    ref = [1.0, 0.0, 0.0] if abs(a[0]) < 0.9 else [0.0, 1.0, 0.0]
    d = sum(r * v for r, v in zip(ref, a))
    u = [r - d * v for r, v in zip(ref, a)]
    nu = math.sqrt(sum(v * v for v in u)) or 1.0
    u = [v / nu for v in u]
    w = [a[1] * u[2] - a[2] * u[1], a[2] * u[0] - a[0] * u[2], a[0] * u[1] - a[1] * u[0]]
    if a[2] < 0 and abs(a[2]) > 0.9:  # vertical, pushing down: keep w = +y so offsets read as plain x / y
        w = [-v for v in w]
    return u, w


def insert_waypoints(approach, target, step_mm: float) -> list[list[float]]:
    """Points every ~step_mm along the straight line approach→target (any direction), orientation of target."""
    dist = math.dist(approach[:3], target[:3])
    steps = max(1, int(math.ceil(dist * 1000 / step_mm)))
    pts = []
    for k in range(1, steps + 1):
        f = k / steps
        p = list(target)
        p[:3] = [a + (t - a) * f for a, t in zip(approach[:3], target[:3])]
        pts.append(p)
    return pts


def step_insert(ctx: SkillContext, end: str):
    """Guarded insertion from the approach pose to the port pose, ~1 mm at a time, force-capped.

    Works along ANY axis: the line from approach_port_X to port_X is the insertion direction (vertical for
    the SC adapter, tilted/horizontal for the SFP cage). Teach approach_port_X ON that axis.
    With a taught entry_X pose the tap search (tap_search.py) is used instead. Without it:
    retry k shifts both poses perpendicular to the axis along a square spiral (spiral search, PDF step 6).
    """
    ctx.runner.latched.pop(end, None)
    approach = ctx.plug_pose(free_pose(ctx, end), end)
    target = ctx.plug_pose(f"port_{end}", end)
    if ctx.robot.poses.get(f"entry_{end}"):
        entry = ctx.plug_pose(f"entry_{end}", end)
        if math.dist(entry[:3], target[:3]) < 0.004:
            raise StepFailed(f"entry_{end} and port_{end} are less than 4 mm apart: teach them again", False)
        with ctx.by_touch():
            ctx.move_l(approach)
        ctx.runner.latched[end] = TapSearch(ctx, entry, target, perpendicular_axes(entry, target), ForceLimit).run()
        return
    off = perpendicular_offset(approach, target, ctx.spiral, ctx.p.spiral_step_mm)
    for p in (approach, target):
        for k in range(3):
            p[k] += off[k]
    if ctx.spiral > 1:
        ctx.event(f"spiral search: offset {math.sqrt(sum(v * v for v in off)) * 1000:.1f} mm "
                  f"perpendicular to the insertion axis")
    ctx.move_l(approach)
    ctx.robot.tare_fingertip_quiet()   # at the approach pose, not touching: the measured push starts here
    ctx.zero_force()
    f0 = ctx.force()
    for p in insert_waypoints(approach, target, ctx.p.insert_step_mm):
        ctx.move_l(p, ctx.p.insert_speed)
        f = ctx.force()
        if f0 and f and None not in f0 and None not in f:
            contact = math.dist(f, f0)
            ctx.runner.peak = max(ctx.runner.peak, contact)
            ctx.robot.tries.note_peak(contact)
            if contact > ctx.robot.guard.limit("insert"):
                depth = math.dist(approach[:3], p[:3]) * 1000
                ctx.robot.guard.fire(contact)
                raise ForceLimit(f"{ForceGuard.text(ctx.robot.guard.take_trip())} at {depth:.1f} mm depth")


def step_verify(ctx: SkillContext, end: str):
    latched = ctx.runner.latched.get(end)   # the tug test ran at the end of the insertion, with the plug still gripped
    ctx.gripper_open()
    time.sleep(0.3)
    here = ctx.tcp()
    back = grip.rotate(here[3:7], [0.0, 0.0, -ctx.p.let_go_mm / 1000.0])
    with ctx.by_touch():     # back along the gripper: the cable comes out between the open fingers
        ctx.move_l([*(a + b for a, b in zip(here[:3], back)), *here[3:7]])
    if latched:
        ctx.event("seated: tug test passed", "success")
    else:
        ctx.event("seated by position only, " + ("NO latch felt in the tug test" if latched is False else "no tug test")
                  + ": check by hand", "recovery")


def step_leave(ctx: SkillContext, end: str):
    """Straight up to the height of the way across."""
    here = ctx.tcp()
    if here[2] < ctx.p.travel_z:
        with ctx.by_touch():
            ctx.move_l([*here[:2], ctx.p.travel_z, *here[3:7]])


STEP_FUNCS = {"to_start": step_to_start, "leave": step_leave,
              "locate": step_locate, "grasp": step_grasp, "extract": step_extract, "transfer": step_transfer,
              "align": step_align, "insert": step_insert, "verify": step_verify}


# ====================================================================== runner
class SkillRunner:
    def __init__(self, robot, params: SkillParams | None = None):
        self.robot = robot
        self.params = params or SkillParams()
        self.cancel = threading.Event()
        self.running = False
        self.name = ""
        self.plan: list[dict] = []     # [{"end", "step", "state": pending|active|done|failed|skipped, "attempt"}]
        self.events: list[dict] = []
        self.result: str | None = None
        self.peak = 0.0
        self.t0 = 0.0
        self.recoveries = 0
        self.latched: dict = {}        # end -> result of the last tug test (tap_search.py)

    def event(self, text: str, kind: str = "info"):
        # the latest reason is also shown on the step's line in the program trace
        active = next((p for p in self.plan if p["state"] == "active"), None)
        if active is not None:
            active["note"] = text
            active["note_kind"] = kind
            if kind == "recovery":  # kept separately: later info messages must not hide a recovery
                active["recovery"] = text
        self.events.append({"t": time.strftime("%H:%M:%S"), "text": text, "kind": kind})
        self.events = self.events[-40:]
        self.robot.log("skill", text, kind)

    def status(self) -> dict:
        cur = next((p for p in self.plan if p["state"] == "active"), None)
        return {
            "running": self.running,
            "name": self.name,
            "plan": self.plan,
            "current": cur,
            "events": self.events[-12:],
            "result": self.result,
            "elapsed_s": round(time.time() - self.t0, 1) if self.running else None,
            "params": {"insert_force_n": self.robot.guard.limit("insert"), "insert_speed_mm_s": self.params.insert_speed * 1000,
                       "max_insert_attempts": self.params.max_attempts.get("insert", 1)},
        }

    def make_plan(self, kind: str, end: str | None, step: str | None) -> list[dict]:
        if kind == "full":
            return [self._item(e, s) for e in ("A", "B") for s in STEPS]
        if kind == "end":
            return [self._item(end, s) for s in STEPS]
        return [self._item(end, step)]

    @staticmethod
    def _item(end: str, step: str) -> dict:
        return {"end": end, "step": step, "state": "pending", "attempt": 0, "note": "", "note_kind": "", "recovery": ""}

    def run(self, who: str, kind: str, end: str | None = None, step: str | None = None, plan=None) -> str:
        """Blocking; called on the robot's motion worker (busy is held for the whole run).
        kind "mission": plan = [(end, step), ...] for the orchestrator, step = its name."""
        self.cancel.clear()
        self.plan = [self._item(*p) for p in plan] if plan else self.make_plan(kind, end, step)
        self.name = step if plan else {"full": "Full run (A then B)", "end": f"End {end}: all steps"}.get(kind, f"{step} {end}")
        self.events = []
        self.result = None
        self.peak = 0.0
        self.recoveries = 0
        self.running = True
        self.t0 = time.time()
        own_try = not self.robot.tries.current
        if own_try:
            self.robot.tries.start(who, f"skill: {self.name}")
        ok = False
        reason = ""
        try:
            for item in self.plan:
                self._run_step(item)
            ok = True
            self.result = "success"
            self.event(f"{self.name}: done in {time.time() - self.t0:.0f} s", "success")
            return "success"
        except Cancelled:
            reason = "stopped by the operator"
            self.result = "stopped"
            self.event("STOP: run aborted, no retry", "error")
            raise CellError("stopped: run aborted by STOP")
        except StepFailed as e:
            reason = e.reason
            self.result = "failed"
            self.event(f"failed: {e.reason}", "error")
            raise CellError(f"skill failed: {e.reason}")
        finally:
            for item in self.plan:
                if item["state"] in ("pending", "active"):
                    item["state"] = "failed" if item["state"] == "active" else "skipped"
            self.running = False
            self.robot.guard.end()
            self.robot._busy_label_override = None
            if own_try and self.robot.tries.current:
                self.robot.tries.end(ok, "" if ok else reason)

    def _run_step(self, item: dict):
        step, end = item["step"], item["end"]
        func = STEP_FUNCS[step]
        max_att = self.params.max_attempts.get(step, 1)
        if step == "grasp" and self.robot.pick_with_model.get(end):
            max_att += self.params.model_tries
        item["state"] = "active"
        self.robot.tries.step(step)
        ctx = SkillContext(self.robot, self)
        ctx.step, ctx.end = step, end
        if step in ("grasp", "transfer", "align"):  # these start in free air; extract and verify may not
            self.robot._rezero_if_moved_and_free()   # jogged or hand-guided since the last zero: the estimate's offset moved
            self.robot.guard.tare_if_free()
        for attempt in range(1, max_att + 1):
            ctx.attempt = item["attempt"] = attempt
            self.robot._busy_label_override = f"skill: {step} {end}" + (f" (try {attempt})" if attempt > 1 else "")
            self.robot.guard.begin(step)
            try:
                func(ctx, end)
                item["state"] = "done"
                return
            except Cancelled:
                raise
            except StepFailed as e:
                if not e.recoverable or attempt == max_att:
                    if isinstance(e, ForceLimit):  # do not leave the arm pressing or pulling
                        self.event(f"{e.reason} in {step} {end} → arm stopped, backing off, a person must check", "error")
                        self._release(ctx)
                    item["state"] = "failed"
                    raise StepFailed(f"{step} {end}: {e.reason}" + (f" after {attempt} attempts" if attempt > 1 else ""), False)
                self.event(f"retry {attempt}/{max_att - 1} in {step} {end}: {e.reason} → back off", "recovery")
                self.robot.tries.add_retry()
                ctx.spiral += 1  # a jam: search the next position
                self._back_off(ctx)
            except CellError as e:
                msg = str(e).lower()
                # Decide by our own STOP flag and the robot's real mode, not by the error text:
                # a protective stop can also end a move with a "stopped ..." message.
                if self.cancel.is_set():
                    raise Cancelled()
                protective = "protective" in msg or self._mode_is_protective()
                if not protective and "stopped" in msg:
                    raise Cancelled()  # stopped from elsewhere (e.g. another tool): never retry on our own
                if protective:
                    if self.recoveries >= self.params.max_recoveries or attempt == max_att:
                        item["state"] = "failed"
                        raise StepFailed(f"{step} {end}: protective stop, recovery limit reached", False)
                    self.recoveries += 1
                    self.robot.tries.add_recovery()
                    self.event(f"protective stop in {step} {end} → recover, back off, retry", "recovery")
                    time.sleep(0.3)
                    self.cell_recover()
                    self._back_off(ctx)
                    continue
                item["state"] = "failed"
                raise StepFailed(f"{step} {end}: {e}", False)

    def _mode_is_protective(self) -> bool:
        try:
            return "protective" in str(self.robot.cell.state().get("mode", "")).lower()
        except Exception:  # noqa: BLE001
            return False

    def cell_recover(self):
        self.robot.cell.recover()
        for _ in range(30):  # wait until the cell reports ready again
            if str(self.robot.cell.state().get("mode")) == "ready":
                return
            time.sleep(0.1)
        raise StepFailed("did not become ready after recover", False)

    def _back_off(self, ctx: SkillContext):
        """Back the way the arm came (works for tilted ports too); straight up if no path is known."""
        dist = self.params.backoff_mm / 1000.0
        back = self.robot.guard.path_back(dist)
        for _ in range(20):  # let the stopped move come to rest first
            if not self.robot.cell.state().get("moving"):
                break
            time.sleep(0.05)
        self.robot.guard.begin(self.robot.guard.step, new_path=False)  # starts above the limit: may back out
        if back:
            ctx.move_l(back)
        else:
            ctx.rel_z(dist)

    def _release(self, ctx: SkillContext):
        """Last back-off of a failed step. If it does not work the arm stays where it is, stopped."""
        try:
            self._back_off(ctx)
        except Cancelled:
            raise
        except (StepFailed, CellError) as e:
            if self.cancel.is_set():
                raise Cancelled()
            self.event(f"could not back off: {e}", "error")
