"""Pick-up with the trained GR00T model: it looks through both cameras and drives the arm to the plug.

The model decides where to go and when to close. Then this code takes over again: the arm holds still, the gripper
closes, its width is checked, and the pull-out is a straight move (skills.py).

Needs the model's server on the GPU machine (scripts/serve.sh), the SSH tunnel (see scripts/run_policy.py) and
`pip install msgpack msgpack-numpy pyzmq opencv-python` here. Start pose, task text and bounds: configs/pickup.json,
all taken from the training recordings. The task text must be word for word the one from the training.

Bounds while the model drives: every joint within max_delta_deg of the start pose, fingertips above floor_m, no jumps,
the force guard (limits "model A" / "model B"), STOP. Nothing else prevents a collision: a person at the e-stop.
"""

from __future__ import annotations

import importlib.util
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor

from .camera_stream import CameraStream
from .config import REPO

EVERY_S = 0.4          # a new look this often
HOLD_S = 2.0           # the first batch holds the arm while the model thinks
CLOSE_VOTES = 2        # this many answers in a row must say "close"
SIZE = (640, 480)      # the dataset's images


def load_config() -> dict:
    return json.loads((REPO / "configs" / "pickup.json").read_text(encoding="utf-8"))


def _runner():
    """scripts/run_policy.py: the model's client, the arm model and the image format, shared with the stand-alone runner."""
    spec = importlib.util.spec_from_file_location("run_policy", REPO / "scripts" / "run_policy.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ModelUnavailable(Exception):
    """No model to ask: nothing has moved."""


class Gr00tModel:
    """Looks and asks. plan() -> (seconds since the look, joints seen, 16 joint targets, 16 gripper values)."""

    def __init__(self, robot, server: str, task: str):
        self.robot, self.task = robot, task
        try:
            self.rp = _runner()
            host, _, port = server.rpartition(":")
            self.client = self.rp.Gr00t(host, int(port))
            self.cameras = self.client.cameras()
        except ImportError as e:
            raise ModelUnavailable(f"a Python package is missing: {e}")
        except Exception as e:  # noqa: BLE001
            raise ModelUnavailable(str(e))
        self.stream = CameraStream(robot.s.address, self.cameras, robot.s.foxglove_port)
        self.stream.ready()        # without it every image is asked from the cell: too slow, and said so
        self.pool = ThreadPoolExecutor(len(self.cameras) + 1)
        robot.model_looks = True   # the UI stops fetching images itself: the Wi-Fi is for the model now

    def fingertip_height(self, joints) -> float:
        return float(self.rp.fingertips(joints)[2])

    def _image(self, name):
        import cv2
        import numpy as np
        jpg = self.stream.jpeg(name) or self.robot.cell.image(name)
        if name in self.robot._cams:  # the UI shows what the model sees
            self.robot._cams[name].update(jpg=jpg, t=time.time(), error="")
        return self.rp.as_recorded(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR), *SIZE)

    def plan(self, timeout_ms=None):
        at = time.monotonic()
        images = {n: self.pool.submit(self._image, n) for n in self.cameras}
        width = self.pool.submit(self.robot.cell.gripper_state)
        joints = self.robot.cell.state()["position"]
        seen = {"joints": joints, "width": width.result()["width"], "images": {n: i.result() for n, i in images.items()}}
        targets, closing = self.client(seen, self.task, timeout_ms)
        return time.monotonic() - at, list(joints), [list(map(float, t)) for t in targets], list(map(float, closing))

    def close(self):
        self.robot.model_looks = False
        self.pool.shutdown(wait=False)
        self.client.close()
        self.stream.close()


STEP_S = 1 / 15        # between two targets: the recordings' frame interval
JUMP_RAD = 0.7
CLOSE_ABOVE = 0.7
AHEAD_MIN_S = 0.02
THERE_RAD = 0.01       # this close to where it wants to close: the arm has arrived


def batch(targets, elapsed, here, start, delta, floor, height):
    """The targets still to come as a servo batch, kept inside the bounds. Returns (times, positions, held)."""
    times, positions, last, held = [], [], list(here), False
    for k, target in enumerate(targets):
        ahead = (k + 1) * STEP_S - elapsed
        if ahead < AHEAD_MIN_S:
            continue
        inside = [min(max(t, s - delta), s + delta) for t, s in zip(target, start)]
        held |= inside != list(target)
        h = height(inside)
        if h < floor and h < height(last):  # below the floor only upwards
            inside, held = last, True
        times.append(ahead)
        positions.append(inside)
        last = inside
    return times, positions, held


def drive_to_plug(ctx, model, cfg: dict, fail) -> None:
    """The model drives until it wants to close the gripper; the arm then stands still. fail(text) -> exception."""
    cell, delta = ctx.cell, math.radians(cfg["max_delta_deg"])
    start = list(cell.state()["position"])
    votes, told, began = 0, False, time.monotonic()
    ctx._guarded(cell.servo_start)
    try:
        ctx._guarded(lambda: cell.servo([HOLD_S], [start]))
        while time.monotonic() - began < cfg["seconds"]:
            ctx.check()
            elapsed, here, targets, closing = model.plan()
            ctx.check()  # STOP while the model was thinking: send nothing any more
            if any(not math.isfinite(v) for t in targets for v in t):
                raise fail("the model's answer makes no sense")
            if max(abs(a - b) for t in targets for a, b in zip(t, here)) > JUMP_RAD:
                raise fail("the model asked for a jump")
            due = min(int(elapsed / STEP_S), len(closing) - 1)
            # what it plans for after closing (the lift) must not happen before the gripper has closed
            first = next((k for k, c in enumerate(closing) if c > CLOSE_ABOVE), None)
            if first is not None:
                # "close in a moment", said again and again by a model whose arm is already there, means: close
                soon = first - due <= EVERY_S / STEP_S and max(abs(a - b) for a, b in zip(targets[first], here)) < THERE_RAD
                votes = votes + 1 if closing[due] > CLOSE_ABOVE or soon else 0
                targets = [*targets[:first + 1], *[targets[first]] * (len(targets) - first - 1)]
            else:
                votes = 0
            times, positions, held = batch(targets, elapsed, here, start, delta, cfg["floor_m"], model.fingertip_height)
            if not times:
                raise fail(f"the model answers too slowly ({elapsed:.1f} s)")
            ctx._guarded(lambda: cell.servo(times, positions))
            if held and not told:
                told = True
                ctx.event("the model wants to leave its allowed area: held at the edge")
            if votes >= CLOSE_VOTES:
                ctx.event(f"model: at the plug after {time.monotonic() - began:.0f} s → close")
                break
            time.sleep(max(0.0, EVERY_S - elapsed))
        else:
            raise fail(f"the model did not reach the plug within {cfg['seconds']:.0f} s")
        last = None
        for _ in range(40):  # let it come to rest
            ctx.check()
            q = cell.state()["position"]
            if last and max(abs(a - b) for a, b in zip(q, last)) < 2e-4:
                break
            last = q
            time.sleep(0.05)
    finally:
        try:
            cell.servo_stop()
        except Exception:  # noqa: BLE001  (already ended by STOP or the guard; the cell ends it by itself after 1 s)
            pass
