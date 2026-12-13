"""Grip correction and pick-up by the trained model, in mock mode (no robot, no GPU)."""

import math
import random

import pytest
from cell_api import CellError

from src.operator_ui import grip, model_pick
from src.operator_ui.geometry import quat_normalize
from tests.test_operator_ui import drive, env, ready, run_and_wait, seeded, status, wait  # noqa: F401


def rand_pose(r, t=0.5):
    return [r.uniform(-t, t) for _ in range(3)] + quat_normalize([r.gauss(0, 1) for _ in range(4)])


def same(a, b, tol=1e-9):
    return math.dist(a[:3], b[:3]) < tol and abs(abs(sum(x * y for x, y in zip(a[3:7], b[3:7]))) - 1) < tol


def log(app):
    return " | ".join(a["action"] for a in app.state.robot.actions)


def by_model(c, end, on=True):
    r = c.post("/api/skills/pickup", json={"client": "A", "end": end, "model": on})
    assert r.status_code == 200, r.json()


def test_correction_brings_the_plug_to_the_same_place():
    """The plug's own pose in the port must not depend on how it was gripped."""
    r = random.Random(1)
    for _ in range(50):
        taught_grip, port, plug_in_tool = rand_pose(r), rand_pose(r), rand_pose(r, 0.02)
        slip = [r.uniform(-.02, .02), 0.0, r.uniform(-.02, .02), 0.0, math.sin(a := r.uniform(-.2, .2)), 0.0, math.cos(a)]
        now = grip.compose(taught_grip, slip)
        plug = grip.compose(taught_grip, plug_in_tool)                       # in its holder: does not move
        plug_in_tool_now = grip.compose(grip.inverse(now), plug)
        target = grip.corrected(port, grip.plug_shift(taught_grip, now))
        assert same(grip.compose(target, plug_in_tool_now), grip.compose(port, plug_in_tool))


def test_offset_along_the_closing_direction_is_ignored():
    taught = [0.3, -0.5, 0.03, *quat_normalize([0.1, 0.8, -0.1, 0.5])]
    now = grip.compose(taught, [0, 0.004, 0, 0, 0, 0, 1])                    # the pads centre the plug again
    assert same(grip.corrected(taught, grip.plug_shift(taught, now)), taught)


def test_batch_keeps_the_bounds():
    start = [0.0] * 6
    up = [[0.5, 0, 0, 0, 0, 0]] * 16
    _, pos, held = model_pick.batch(up, 0.1, start, start, 0.2, 0.02, lambda q: 0.1)
    assert held and all(p[0] == 0.2 for p in pos)
    down = [[0, -0.01 * k, 0, 0, 0, 0] for k in range(1, 17)]
    _, pos, held = model_pick.batch(down, 0.0, start, start, 0.2, 0.02, lambda q: 0.1 + q[1])
    assert held and min(0.1 + p[1] for p in pos) >= 0.02 - 1e-9
    times, _, _ = model_pick.batch(up, 0.5, start, start, 1, 0, lambda q: 0.1)
    assert times[0] > 0 and times == sorted(times)


def test_model_pickup_then_corrected_insert(env):
    c, cell, app = env
    seeded(c, cell)
    by_model(c, "B")
    s = run_and_wait(c, 90, kind="end", end="B")
    assert s["skill"]["result"] == "success", s["skill"]["events"]
    grasp = next(p for p in s["skill"]["plan"] if p["step"] == "grasp")
    assert grasp["attempt"] == 1 and "-3.1 mm sideways" in grasp["note"]      # really the model's own grip
    assert "servo_start" in cell.calls and cell.model_calls > 2


def test_without_the_correction_the_same_grip_misses_the_port(env, monkeypatch):
    c, cell, _ = env
    seeded(c, cell)
    by_model(c, "B")
    monkeypatch.setattr(grip, "corrected", lambda pose, shift: list(pose))
    s = run_and_wait(c, 90, kind="end", end="B")
    assert s["skill"]["result"] == "failed" and "insert B" in s["last_error"]["text"]


def test_no_model_falls_back_to_the_taught_grip(env, monkeypatch):
    c, cell, app = env
    seeded(c, cell)
    by_model(c, "A")

    def none(*_):
        raise model_pick.ModelUnavailable("the model doesn't answer")
    monkeypatch.setattr(app.state.robot, "make_model", none)
    s = run_and_wait(c, kind="step", end="A", step="grasp")
    assert s["skill"]["result"] == "success" and "→ taught grip" in log(app) and "servo_start" not in cell.calls


def test_model_gripping_elsewhere_is_refused_then_taught(env):
    c, cell, app = env
    seeded(c, cell)
    cell.model_error = (0.012, 0.0, 0.0)                                     # 12 mm off, 8 mm allowed
    by_model(c, "A")
    s = run_and_wait(c, 60, kind="step", end="A", step="grasp")
    assert s["skill"]["result"] == "success" and "away from the plug" in log(app) and "failed 2 times" in log(app)


def test_nothing_in_the_holder_is_a_failed_grasp(env):
    c, cell, _ = env
    seeded(c, cell)
    cell.plugs.clear()
    s = run_and_wait(c, kind="step", end="A", step="grasp")
    assert s["skill"]["result"] == "failed" and "no plug gripped" in s["last_error"]["text"]


def test_a_gripper_that_did_not_move_is_asked_again(env, monkeypatch):
    """Seen on C-06: "gripper_move: failed, the gripper at 0.0 mm" while it stayed wide open."""
    c, cell, app = env
    seeded(c, cell)
    by_model(c, "B")
    real, asked = cell.gripper_move, []

    def flaky(width, force):
        if width > 0.05:                                                     # opening
            return real(width, force)
        asked.append(width)
        if len(asked) == 1:
            raise CellError("gripper_move: failed, the gripper at 0.0 mm")
        return real(width, force)
    monkeypatch.setattr(cell, "gripper_move", flaky)
    s = run_and_wait(c, 60, kind="step", end="B", step="grasp")
    assert s["skill"]["result"] == "success" and len(asked) == 2 and "did not move" in log(app)


def test_stop_while_the_model_drives(env):
    c, cell, _ = env
    seeded(c, cell)
    by_model(c, "B")
    cell.model_error = (0.05, 0.05, 0)                                       # a long way
    c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "B", "step": "grasp"})
    wait(lambda: cell._servo is not None, 10)
    c.post("/api/stop", json={"client": "B"})                                # anyone may stop
    wait(lambda: not status(c)["busy"], 5)
    assert status(c)["skill"]["result"] == "stopped" and not cell.moving
    here = list(cell.position)
    wait(lambda: cell._servo is None, 2)
    assert here == cell.position


def test_force_limit_while_the_model_drives(env):
    c, cell, app = env
    seeded(c, cell)
    by_model(c, "B")
    app.state.robot.lim.force_stop_n["model B"] = 20.0
    cell.model_error = (0.05, 0.05, 0)
    c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "B", "step": "grasp"})
    wait(lambda: cell._servo is not None, 10)
    cell.contact_n = 60.0
    wait(lambda: "force limit" in log(app), 10)
    cell.contact_n = 0.0
    c.post("/api/stop", json={"client": "A"})


def test_opening_the_gripper_forgets_the_grip(env):
    c, cell, app = env
    seeded(c, cell)
    run_and_wait(c, kind="step", end="B", step="grasp")
    assert "B" in app.state.robot.grips
    c.post("/api/gripper", json={"client": "A", "action": "open"})
    wait(lambda: not app.state.robot.grips, 5)
