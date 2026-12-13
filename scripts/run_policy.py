"""Let a trained GR00T model drive the arm: cameras and joints in, joint targets and the gripper out (Windows).

On the GPU machine:   bash scripts/serve.sh <checkpoint>
On the laptop, in a terminal of its own (GR00T's server has no password, so it only listens inside the tunnel):
  ssh -N -L 5555:127.0.0.1:5557 <the GPU machine>
Then, first without moving anything:
  python scripts/run_policy.py --host <the cell> --task "pick up the SFP connector" --dry-run
  python scripts/run_policy.py --host <the cell> --task "pick up the SFP connector" --no-gripper

--task must be word for word a task of the training. The cell's token comes from CELL_TOKEN.

SPACE stops the arm. It also stops by itself when:
  it presses with more than --max-force for a quarter second (a rough estimate from the motors, compared with the start)
  the open fingers touch something with more than --max-touch (measured in the fingertips, compared with the start)
  the model asks for a jump, or it or the cell stops answering
The fingertips stay above --floor, every joint within --max-delta-deg of where it started.
Nothing else prevents collisions. Someone at the emergency stop, always.

Needs: pip install -r requirements-policy.txt, and the cell's client (cell_api).
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import msgpack
import msgpack_numpy
import numpy as np
import zmq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.operator_ui.camera_stream import CameraStream  # noqa: E402
from src.operator_ui.fingertip import FoxgloveSource  # noqa: E402

STEP_S = 1 / 15  # between two targets: the recordings' frame interval
HORIZON = 16
AHEAD_MIN_S = 0.02  # a target due sooner is late
HOLD_S = 2.0  # the first batch holds the arm while the model thinks
JUMP_RAD = 0.7  # a target further from the arm than this is no motion the cell could do in time
MODEL_M = 0.01  # this file's arm against the real one
CLOSE_ABOVE, OPEN_BELOW = 0.7, 0.3  # the gripper's action, 0 open .. 1 close; in between: as it is
PRESS_S = 0.25  # the motor estimate must stay above --max-force this long: in good recordings it jumps to 75 N for 0.03 s
NEAR_M = 0.004  # this close to where the model wants to close: the arm has arrived
TOUCH_S = 0.08  # the same for the fingertip sensors, which measure
PULLED = "the plug is pulled out far enough"
PULL_SPEED = 0.01  # m/s
ARRIVED = "the model wants to close the gripper here"
SLIDE_MAX_MM, SLIDE_SPEED = 15, 0.01  # m/s
PICKUP = Path(__file__).resolve().parents[1] / "configs" / "pickup.json"
START_FROM_MM, START_SPEED, LIFT_SPEED = 90, 0.1, 0.02  # --go-to-start: only from above the plugs; rad/s, m/s
LANGUAGE = "annotation.human.task_description"

# The UFactory 850 (the organisers' URDF): xyz (m) and rpy (rad) before each joint, every axis z
H = math.pi / 2
JOINTS = [
    ((0, 0, 0.364), (0, 0, 0)),
    ((0, 0, 0), (H, -H, 0)),
    ((0.39, 0, 0), (-math.pi, 0, -H)),
    ((0.15, 0.426, 0), (-H, 0, 0)),
    ((0, 0, 0), (-H, 0, 0)),
    ((0, -0.09, 0), (H, 0, 0)),
]
TCP = (0, 0, 0.229, 1)  # flange to fingertips


def transform(xyz, rpy):
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    t = np.eye(4)
    t[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    t[:3, 3] = xyz
    return t


FIXED = [transform(xyz, rpy) for xyz, rpy in JOINTS]


def fingertips(q):
    """Where the fingertips are (m, base frame) with these joints."""
    t = np.eye(4)
    for fixed, angle in zip(FIXED, q):
        t = t @ fixed @ transform((0, 0, 0), (0, 0, angle))
    return (t @ np.array(TCP))[:3]


class Gr00t:
    """The client of GR00T's policy server (its own one needs the whole gr00t package)."""

    def __init__(self, host, port, timeout_s=3.0):
        self.address, self.timeout_ms = f"tcp://{host}:{port}", int(timeout_s * 1000)
        self.socket, self.jpeg = None, False

    def call(self, endpoint, data=None, timeout_ms=None):
        if self.socket is None:  # kept open: connecting anew costs a quarter of a second through the tunnel
            self.socket = zmq.Context.instance().socket(zmq.REQ)
            self.socket.setsockopt(zmq.LINGER, 0)
            self.socket.connect(self.address)
        self.socket.setsockopt(zmq.RCVTIMEO, timeout_ms or self.timeout_ms)
        request = {"endpoint": endpoint} | ({} if data is None else {"data": data})
        try:
            self.socket.send(msgpack.packb(request, default=msgpack_numpy.encode))
            answer = msgpack.unpackb(self.socket.recv(), object_hook=msgpack_numpy.decode, raw=False)
        except zmq.ZMQError:
            self.close()  # a late answer must never be taken for the next one
            raise RuntimeError("the model doesn't answer: server running, tunnel open?") from None
        if isinstance(answer, dict) and "error" in answer:
            raise RuntimeError(f"the model's server: {answer['error']}")
        return answer

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None

    def packed(self, image):
        """One image (RGB) as the server takes it: a JPEG for scripts/jpeg_relay.py, else the raw array."""
        if not self.jpeg:
            return image[None, None]
        done, data = cv2.imencode(".jpg", cv2.cvtColor(image, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 92])
        return {"jpeg": data.tobytes()}

    def cameras(self):
        """The cameras the model was trained with; refuses a model that isn't for this arm."""
        try:
            self.jpeg = bool(self.call("takes_jpeg").get("takes_jpeg"))
        except RuntimeError as error:
            if "doesn't answer" in str(error):
                raise
            print("the server takes raw images only: slow. Start it with scripts/serve.sh, tunnel to port 5557")
        config = self.call("get_modality_config")
        config = {name: part.get("as_json", part) for name, part in config.items()}
        config = {name: json.loads(part) if isinstance(part, str) else part for name, part in config.items()}
        keys = {name: part["modality_keys"] for name, part in config.items()}
        if keys["state"] != ["arm", "gripper"] or keys["action"] != ["arm", "gripper"]:
            raise RuntimeError(f"this model is for another robot: {keys}")
        if len(config["action"]["delta_indices"]) != HORIZON:
            raise RuntimeError(f"the model predicts {len(config['action']['delta_indices'])} steps, not {HORIZON}")
        return keys["video"]

    def __call__(self, seen, task, timeout_ms=None):
        """The next 16 joint targets (rad) and the gripper's (0 open .. 1 close), STEP_S apart."""
        observation = {
            "video": {name: self.packed(image) for name, image in seen["images"].items()},
            "state": {
                "arm": np.array(seen["joints"], np.float32)[None, None],
                "gripper": np.array([[[seen["width"]]]], np.float32),
            },
            "language": {LANGUAGE: [[task]]},
        }
        action, _ = self.call("get_action", {"observation": observation}, timeout_ms)
        arm, gripper = np.array(action["arm"][0], float), np.array(action["gripper"][0], float)[:, 0]
        if arm.shape != (HORIZON, 6) or not (np.isfinite(arm).all() and np.isfinite(gripper).all()):
            raise RuntimeError(f"the model's answer makes no sense: {arm.shape}")
        return arm, gripper


def as_recorded(image, width, height):
    """The camera's image as the cell records it: its centre in the dataset's shape, shrunk. In RGB, as in training."""
    h, w = image.shape[:2]
    if w * height > h * width:
        keep = round(h * width / height)
        image = image[:, (w - keep) // 2 : (w - keep) // 2 + keep]
    else:
        keep = round(w * height / width)
        image = image[(h - keep) // 2 : (h - keep) // 2 + keep]
    if image.shape[:2] != (height, width):
        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


class Eyes:
    """Asks the cell for everything the model sees, all at once."""

    def __init__(self, cell, cameras, size, stream=None):
        self.cell, self.cameras, self.size, self.stream = cell, cameras, size, stream
        self.pool = ThreadPoolExecutor(len(cameras) + 1)

    def image(self, name):
        """The camera's image now: from the live stream, else asked from the cell (seconds per image)."""
        jpeg = self.stream.jpeg(name) if self.stream else None
        if jpeg is None:
            return self.cell.image_array(name)
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)

    def look(self):
        at = time.monotonic()
        images = {name: self.pool.submit(self.image, name) for name in self.cameras}
        gripper = self.pool.submit(self.cell.gripper_state)
        state = self.cell.state()
        return {
            "at": at,
            "joints": state["position"],
            "width": gripper.result()["width"],
            "images": {name: as_recorded(image.result(), *self.size) for name, image in images.items()},
        }


def safe_batch(targets, elapsed, here, low, high, floor):
    """The targets still to come as a servo batch (times, positions), and what had to be changed."""
    notes, times, positions = [], [], []
    last = np.array(here, float)
    for k, target in enumerate(targets):
        ahead = (k + 1) * STEP_S - elapsed
        if ahead < AHEAD_MIN_S:
            continue
        inside = np.clip(target, low, high)
        if not np.array_equal(inside, target) and "held at --max-delta-deg or a joint limit" not in notes:
            notes.append("held at --max-delta-deg or a joint limit")
        height = fingertips(inside)[2]
        if height < floor and height < fingertips(last)[2]:  # below the floor only upwards
            inside = last
            if "held at --floor" not in notes:
                notes.append("held at --floor")
        times.append(ahead)
        positions.append(inside.tolist())
        last = inside
    return times, positions, notes


def force_of(state):
    """The controller's estimate of the force on the tool (N); None without one."""
    extras = state.get("extras") or {}
    force = np.array([extras.get(f"estimated_tcp_wrench_{i}", math.nan) for i in range(3)], float)
    return force if np.isfinite(force).all() else None


class Lasting:
    """True once a value has stayed above its limit for long enough: one high reading is noise, a push lasts."""

    def __init__(self, limit, seconds):
        self.limit, self.seconds, self.since, self.most = limit, seconds, None, 0.0

    def over(self, value, now):
        self.most = max(self.most, value)
        if value <= self.limit:
            self.since = None
            return False
        self.since = now if self.since is None else self.since
        return now - self.since >= self.seconds


class CloseVote:
    """Whether the arm has arrived: the model says "close" now, or in a moment without moving on, twice in a row."""

    def __init__(self, every):
        self.soon, self.votes = int(every / STEP_S), 0

    def arrived(self, closing, targets, here, elapsed):
        due = min(int(elapsed / STEP_S), HORIZON - 1)
        first = next((k for k, c in enumerate(closing) if c > CLOSE_ABOVE), None)
        if first is None or first - due > self.soon:
            self.votes = 0
            return False
        near = np.linalg.norm(fingertips(targets[first]) - fingertips(here)) < NEAR_M
        self.votes = self.votes + 1 if closing[due] > CLOSE_ABOVE or near else 0
        return self.votes >= 2


class Touch:
    """What the sensors in the fingertips measure (N), compared with the start. Only while the gripper is open."""

    def __init__(self, host):
        self.rest, self.now = {}, {}
        self.source = FoxgloveSource(host, on_sample=self.sample)

    def sample(self, side, wrench):
        self.now[side] = (time.monotonic(), np.array(wrench[:3], float))

    def zero(self):
        """Remembers the values at rest; False when the sensors don't answer."""
        end = time.monotonic() + 3
        while len(self.now) < 2 and time.monotonic() < end:
            time.sleep(0.05)
        self.rest = {side: force for side, (_, force) in self.now.items()}
        return len(self.rest) == 2

    def force(self):
        """The stronger side; None without fresh values."""
        fresh = [np.linalg.norm(f - self.rest[s]) for s, (at, f) in self.now.items() if s in self.rest and time.monotonic() - at < 0.5]
        return float(max(fresh)) if fresh else None


class Guard:
    """Watches the force, the robot's mode and the SPACE key, next to the loop, and stops the arm itself."""

    def __init__(self, cell, rest, max_force, touch=None, max_touch=20.0, is_open=lambda: True):
        self.cell, self.rest, self.touch, self.is_open = cell, rest, touch, is_open
        self.press, self.contact = Lasting(max_force, PRESS_S), Lasting(max_touch, TOUCH_S)
        self.why = None  # why it ended
        self.done = threading.Event()
        self.threads = [threading.Thread(target=work, daemon=True) for work in (self.watch, self.keys)]
        for thread in self.threads:
            thread.start()

    def end(self, why):
        if self.why is None:
            self.why = why
            try:
                self.cell.stop()
            except Exception as error:
                print(f"stop: {error}. The cell ends the servo itself when no targets come")

    def watch(self):
        lost = 0
        while not self.done.is_set() and self.why is None:
            try:
                state, lost = self.cell.state(), 0
            except Exception:
                lost += 1
                if lost >= 3:
                    self.end("the cell doesn't answer")
                continue
            force, now = force_of(state), time.monotonic()
            touched = self.touch.force() if self.touch is not None and self.is_open() else None
            if touched is not None and self.contact.over(touched, now):
                self.end(f"the fingertips touched something: {touched:.0f} N")
            elif state["mode"] != "ready":
                self.end(f"the robot is not ready but {state['mode']}")
            elif force is not None and self.rest is not None:
                push = float(np.linalg.norm(force - self.rest))
                if self.press.over(push, now):
                    self.end(f"it pressed with about {push:.0f} N for {PRESS_S} s")
            time.sleep(0.02)

    def keys(self):
        import msvcrt

        while not self.done.is_set() and self.why is None:
            if msvcrt.kbhit() and msvcrt.getwch() == " ":
                self.end("SPACE")
            time.sleep(0.02)


class Gripper:
    """Opens and closes in a thread of its own: the cell answers only when the fingers have stopped."""

    def __init__(self, cell, force, closed):
        self.cell, self.force, self.closed = cell, force, closed
        self.thread = None

    def want(self, action):
        closed = True if action > CLOSE_ABOVE else False if action < OPEN_BELOW else self.closed
        if closed == self.closed or (self.thread is not None and self.thread.is_alive()):
            return
        self.closed = closed
        self.thread = threading.Thread(target=self.move, args=(closed,), daemon=True)
        self.thread.start()

    def move(self, closed):
        print("gripper:", "close" if closed else "open")
        try:
            print("gripper:", self.cell.gripper_move(0.0, self.force) if closed else self.cell.gripper_open())
        except Exception as error:
            print("gripper:", error)


def pickup_of(task):
    """What configs/pickup.json says about this task; empty when it isn't there."""
    entries = json.loads(PICKUP.read_text(encoding="utf-8")).values()
    return next((e for e in entries if isinstance(e, dict) and e["task"] == task), {})


def pull_in_a_line(cell, guarded, pull_mm, max_force):
    """Straight along the recordings' pull-out. Returns why it was stopped, or PULLED."""
    state = cell.state()
    pose = list(state["tcp_pose"])
    print(f"pulling in a straight line: X {pull_mm[0]:+} Y {pull_mm[1]:+} Z {pull_mm[2]:+} mm")
    guard = Guard(guarded, force_of(state), max_force)
    try:
        cell.move_l([p + mm / 1000 for p, mm in zip(pose, pull_mm)] + pose[3:], speed=PULL_SPEED)
    except Exception as error:
        return guard.why or str(error)
    finally:
        guard.done.set()
    return guard.why or PULLED


def drive(cell, guarded, eyes, model, args, caps, gripper, touch=None, pull_m=None):
    """The loop: look, ask, send the targets that are still to come. Returns why it ended."""
    guard = None
    try:
        print(cell.servo_start())
        state = cell.state()
        start = np.array(state["position"], float)
        cell.servo([HOLD_S], [start.tolist()])
        delta = math.radians(args.max_delta_deg)
        low = np.maximum(start - delta, caps["joint_min"])
        high = np.minimum(start + delta, caps["joint_max"])
        guard = Guard(guarded, force_of(state), args.max_force, touch, args.max_touch,
                      lambda: pull_m is None and (gripper is None or not gripper.closed))
        if guard.rest is None:
            print("WARNING: no force estimate from this arm, --max-force does nothing")
        began, turns, slowest, said, vote = time.monotonic(), 0, 0.0, [], CloseVote(args.every)
        while guard.why is None and time.monotonic() - began < args.seconds:
            seen = eyes.look()
            targets, closing = model(seen, args.task)
            if pull_m is not None and np.linalg.norm(fingertips(seen["joints"]) - fingertips(start)) >= pull_m:
                return guard.why or PULLED
            jump = np.abs(targets - seen["joints"]).max()
            if jump > JUMP_RAD:
                return f"the model asked for a jump of {math.degrees(jump):.0f} deg"
            elapsed = time.monotonic() - seen["at"]
            if args.stop_at_close and pull_m is None and vote.arrived(closing, targets, seen["joints"], elapsed):
                cell.servo([0.3], [list(cell.state()["position"])])
                time.sleep(0.4)  # the arm comes to rest
                return guard.why or ARRIVED
            times, positions, notes = safe_batch(targets, elapsed, seen["joints"], low, high, args.floor)
            if guard.why is not None:
                break
            if times:
                cell.servo(times, positions)
            else:
                notes.append(f"too slow: {elapsed:.2f} s, every target was late")
            if notes != said:
                print("; ".join(notes) or "free again")
                said = notes
            if gripper is not None and pull_m is None and not args.stop_at_close:
                due = min(int(elapsed / STEP_S), HORIZON - 1)
                gripper.want(closing[due])
            turns, slowest = turns + 1, max(slowest, elapsed)
            time.sleep(max(0.0, args.every - (time.monotonic() - seen["at"])))
        average = (time.monotonic() - began) / max(turns, 1)
        print(f"{turns} turns, one every {average:.2f} s, the slowest answer {slowest:.2f} s")
        print(f"highest values: motor estimate {guard.press.most:.0f} N, fingertips {guard.contact.most:.1f} N")
        return guard.why or "the time is over"
    except KeyboardInterrupt:
        return "Ctrl-C"
    except Exception as error:  # whatever it is: the arm must stop, and you must read why
        return guard.why if guard is not None and guard.why else f"{type(error).__name__}: {error}"
    finally:
        if guard is not None:
            guard.done.set()
        try:
            print(cell.servo_stop())
        except Exception as error:
            print(f"servo_stop: {error}")


def go_to_start(cell, guarded, end, touch):
    """Slowly to where the recordings of this end began (configs/pickup.json). Returns why it was stopped, or None."""
    goal = np.array(json.loads(PICKUP.read_text(encoding="utf-8"))[end]["start_joints"], float)
    state = cell.state()
    here = np.array(state["position"], float)
    if np.linalg.norm(fingertips(goal) - fingertips(here)) < 0.003 and np.abs(goal - here).max() < math.radians(2):
        print("already at the start position")
        return None
    if state["mode"] != "ready":
        raise SystemExit(f"the robot is not ready but {state['mode']}: enable it first")
    fingers = cell.gripper_state()
    if fingers["width"] < 0.08 or fingers["grip_detected"]:
        raise SystemExit(f"the gripper is not open ({1000 * fingers['width']:.0f} mm): open it fully first, nothing in it")
    guard = Guard(guarded, None, math.inf, touch)  # the motor estimate shifts with the pose: here only touch and SPACE
    try:
        up = START_FROM_MM / 1000 + 0.01 - state["tcp_pose"][2]
        if up > 0.01:
            print(f"first straight up by {1000 * up:.0f} mm, slowly")
            if input("gripper empty, way up free, someone at the E-stop? type go: ").strip().lower() != "go":
                raise SystemExit("nothing moved")
            pose = list(state["tcp_pose"])
            pose[2] += up
            cell.move_l(pose, speed=LIFT_SPEED)
            if guard.why:
                return guard.why
            here = np.array(cell.state()["position"], float)
        return turn_to_start(cell, guard, here, goal)
    except Exception as error:
        return guard.why or str(error)
    finally:
        guard.done.set()


def over_the_plug(cell, guarded, task, touch):
    """Back over the recordings' gripping point, at this height. Only for plugs the recordings took straight from above:
    there the model drifts sideways. Returns why it may not close, or None."""
    entry = pickup_of(task)
    if not entry.get("straight_down"):
        return None
    pose = list(cell.state()["tcp_pose"])
    goal = fingertips(entry["start_joints"])
    off = 1000 * np.array([goal[0] - pose[0], goal[1] - pose[1]])
    far = float(np.linalg.norm(off))
    if far > SLIDE_MAX_MM:
        return f"{far:.0f} mm beside the recordings' gripping point, at most {SLIDE_MAX_MM} are corrected"
    if far < 1:
        return None
    print(f"the model drifted {far:.0f} mm sideways: back by X {off[0]:+.0f}  Y {off[1]:+.0f} mm, slowly")
    guard = Guard(guarded, None, math.inf, touch)
    try:
        cell.move_l([float(goal[0]), float(goal[1]), *pose[2:]], speed=SLIDE_SPEED)
    except Exception as error:
        return guard.why or str(error)
    finally:
        guard.done.set()
    return guard.why


def close_gripper(cell, force):
    """Closes and says what it holds. Asks again when the fingers stayed open (seen on C-06: "failed, ... at 0.0 mm")."""
    for attempt in (1, 2, 3):
        try:
            cell.gripper_move(0.0, force)
        except Exception as error:
            print(f"try {attempt}: {error}")
        time.sleep(0.5)
        fingers = cell.gripper_state()
        if fingers["width"] < 0.05:
            break
    width = 1000 * fingers["width"]
    held = fingers["grip_detected"] and width > 2
    print(f"fingers {width:.1f} mm apart: " + ("something gripped" if held else "STILL OPEN" if width > 50 else "nothing between them"))
    return held


def turn_to_start(cell, guard, here, goal):
    """The second part, from above the plugs: every joint to its start."""
    path = [1000 * fingertips(here + f * (goal - here)) for f in np.linspace(0, 1, 21)]
    turn = math.degrees(np.abs(goal - here).max())
    if path[0][2] < START_FROM_MM:
        raise SystemExit(f"the fingertips are only {path[0][2]:.0f} mm high: jog straight up to {START_FROM_MM} mm first")
    if turn > 60 or min(p[2] for p in path) < path[-1][2] - 5:
        raise SystemExit(f"too far from the start position (one joint by {turn:.0f} deg): move closer by hand first")
    print(f"to the start position: from {path[0].round()} to {path[-1].round()} mm, at most {turn:.0f} deg per joint, slowly")
    if input("way free, gripper empty, someone at the E-stop? type go: ").strip().lower() != "go":
        raise SystemExit("nothing moved")
    if guard.why is None:
        cell.move_j(goal.tolist(), speed=START_SPEED)
    return guard.why


def main():
    from cell_api import Cell

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--host", required=True, help="the cell's address")
    parser.add_argument("--task", required=True, help="word for word as in the training")
    parser.add_argument("--policy", default="127.0.0.1:5555", help="GR00T's server: the tunnel")
    parser.add_argument("--seconds", type=float, default=20.0, help="how long at most")
    parser.add_argument("--every", type=float, default=0.4, help="ask the model this often, s")
    parser.add_argument("--floor", type=float, default=0.0, help="lowest fingertip height, m, base frame")
    parser.add_argument("--max-force", type=float, default=40.0, help="N: above it the arm stops")
    parser.add_argument("--max-touch", type=float, default=20.0, help="N at the open fingertips: above it the arm stops")
    parser.add_argument("--max-delta-deg", type=float, default=10.0, help="raise it once the policy behaves")
    parser.add_argument("--force", type=float, default=10.0, help="grip force, N")
    parser.add_argument("--image-size", type=int, nargs=2, default=[640, 480], help="the dataset's width and height")
    parser.add_argument("--go-to-start", choices=["A", "B"], help="first go where the recordings began: A SFP, B SC")
    parser.add_argument("--stop-at-close", action="store_true", help="stand still where the model wants to close; then close, unless --no-gripper")
    parser.add_argument("--pull", choices=["model", "line"], help="after gripping pull the plug out: the model, or a straight line as in the recordings")
    parser.add_argument("--no-gripper", action="store_true", help="never move the gripper")
    parser.add_argument("--dry-run", action="store_true", help="ask the model three times, move nothing")
    args = parser.parse_args()
    if args.pull:
        args.stop_at_close = True
        if args.no_gripper or "pull_mm" not in pickup_of(args.task):
            raise SystemExit("--pull needs the gripper and a task from configs/pickup.json")
    token = os.environ.get("CELL_TOKEN")
    if not token:
        raise SystemExit('CELL_TOKEN is not set: $env:CELL_TOKEN = "..."')

    cell = Cell(args.host, token)
    caps, state = cell.capabilities(), cell.state()
    off = float(np.linalg.norm(fingertips(state["position"]) - state["tcp_pose"][:3]))
    print(f"arm model against the robot: {1000 * off:.1f} mm")
    if not off < MODEL_M:  # also refuses NaN
        raise SystemExit("the arm model doesn't match the robot: nothing moved")

    if args.go_to_start:
        tips = Touch(args.host)
        why = go_to_start(cell, Cell(args.host, token, timeout_s=1.0, connect_timeout_s=1.0), args.go_to_start, tips if tips.zero() else None)
        tips.source.stop()
        if why:
            raise SystemExit(f"stopped on the way to the start position: {why}")
        state = cell.state()

    host, _, port = args.policy.rpartition(":")
    model = Gr00t(host, port)
    try:
        stream = CameraStream(args.host, model.cameras())
        if not stream.ready():
            print(f"{stream.error or 'a camera is missing in the stream'}: asking the cell for each image, slow")
        eyes = Eyes(cell, model.cameras(), args.image_size, stream)
        model(eyes.look(), args.task, timeout_ms=60000)  # the first answer is the slowest
        for _ in range(3):
            seen = eyes.look()
            looked = time.monotonic() - seen["at"]
            targets, closing = model(seen, args.task)
            took = time.monotonic() - seen["at"]
    except RuntimeError as error:
        raise SystemExit(f"{error}: nothing moved") from None
    way = fingertips(targets[-1]) - fingertips(seen["joints"])
    print(f"cameras {', '.join(eyes.cameras)}: {looked:.2f} s, with the model {took:.2f} s")
    print(f"in {HORIZON * STEP_S:.1f} s it wants to be {np.round(1000 * way).astype(int)} mm (x, y, z) from here,")
    print(f"each joint turned by {np.degrees(targets[-1] - seen['joints']).round(1)} deg, gripper {closing.mean():.2f} (0 open, 1 close)")
    if args.dry_run:
        return
    if took > HORIZON * STEP_S - args.every:
        raise SystemExit("too slow: the arm would stop and go. A faster connection to the GPU machine is needed")
    if state["mode"] != "ready":
        raise SystemExit(f"the robot is not ready but {state['mode']}: cell.enable() first")
    print(f"task: {args.task}. Fingertips {state['tcp_pose'][2]:.3f} m high, floor {args.floor:.3f} m")
    if input("someone at the E-stop, hands off the arm? type go: ").strip().lower() != "go":
        print("nothing moved")
        return

    gripper = None
    if not args.no_gripper:
        fingers = cell.gripper_state()
        gripper = Gripper(Cell(args.host, token), args.force, fingers["grip_detected"] or fingers["width"] < 0.05)
    guarded = Cell(args.host, token, timeout_s=1.0, connect_timeout_s=1.0)
    touch = Touch(args.host)
    if not touch.zero():
        print("WARNING: the fingertip sensors don't answer, only the rough motor estimate stops the arm")
        touch = None
    why = drive(cell, guarded, eyes, model, args, caps, gripper, touch)
    print("ended:", why)
    x, y, z = (1000 * v for v in cell.state()["tcp_pose"][:3])
    print(f"fingertips now at X {x:.0f}  Y {y:.0f}  Z {z:.0f} mm")
    if why != ARRIVED:
        return
    problem = over_the_plug(cell, guarded, args.task, touch)
    if problem:
        raise SystemExit(f"not closing: {problem}")
    if gripper is not None:
        print("closing the gripper, the arm stands still")
        gripped_at = cell.state()["tcp_pose"][:3]
        held = close_gripper(cell, args.force)
        if not args.pull:
            return
        if not held:
            raise SystemExit("nothing gripped: not pulling")
        pull_mm = pickup_of(args.task)["pull_mm"]
        if args.pull == "line":
            why = pull_in_a_line(cell, guarded, pull_mm, args.max_force)
        else:
            print("the model pulls now")
            why = drive(cell, guarded, eyes, model, args, caps, gripper, None, 0.95 * float(np.linalg.norm(pull_mm)) / 1000)
        print("ended:", why)
        fingers, pose = cell.gripper_state(), cell.state()["tcp_pose"]
        print(f"moved {1000 * math.dist(pose[:3], gripped_at):.0f} of {np.linalg.norm(pull_mm):.0f} mm, fingers {1000 * fingers['width']:.1f} mm apart. The gripper stays closed")


if __name__ == "__main__":
    main()
