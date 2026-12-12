"""Tap search tests in mock mode (no robot): python -m pytest tests -q"""

import math

from src.operator_ui.tap_search import ring_points
from tests.test_operator_ui import drive, env, ready, run_and_wait, seeded, status, wait  # noqa: F401


def texts(s):
    return [e["text"] for e in s["skill"]["events"]]


def insert_b(c, timeout=60):
    return run_and_wait(c, timeout, kind="step", end="B", step="insert")


def test_points_start_in_the_middle_and_cover_the_circle():
    pts = ring_points(0.6, 2.0)
    r = [math.hypot(*p) for p in pts]
    assert pts[0] == (0, 0) and r == sorted(r) and max(r) <= 2.0 and len(set(pts)) == len(pts) == 37


def test_finds_an_offset_port_and_wiggles_past_the_detent(env):
    c, cell, app = env
    seeded(c, cell)
    s = insert_b(c)
    assert s["skill"]["result"] == "success", texts(s)
    assert math.dist(cell.tcp_pose[:3], (0.4006, 0.0006, 0.120)) < 1e-4       # really in, not just "done"
    log = " | ".join(a["action"] for a in app.state.robot.actions)
    assert "on the face" in log and "opening found" in log and "wiggle 1/3" in log


def test_port_too_far_away_ends_above_the_port(env):
    c, cell, _ = env
    seeded(c, cell)
    cell.holes[1].update(x=0.404)
    s = insert_b(c)
    assert s["skill"]["result"] == "failed" and "opening not found" in s["last_error"]["text"]
    assert cell.tcp_pose[2] > 0.130                                           # not left pressing on the port


def test_plug_held_higher_than_taught_is_noticed(env):
    c, cell, app = env
    seeded(c, cell)
    cell.holes[1].update(surface_z=0.1265, detent_z=0.0)                      # first tap touches nothing at all
    s = insert_b(c)
    assert s["skill"]["result"] == "success", texts(s)
    assert any("no real entry" in a["action"] for a in app.state.robot.actions)
    assert math.dist(cell.tcp_pose[:3], (0.4006, 0.0006, 0.120)) < 1e-4


def test_stop_ends_the_search(env):
    c, cell, _ = env
    seeded(c, cell, scale=0.5)
    c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "B", "step": "insert"})
    wait(lambda: any("on the face" in t for t in texts(status(c))), 20)
    c.post("/api/stop", json={"client": "B"})
    wait(lambda: not status(c)["busy"], 5)
    assert status(c)["skill"]["result"] == "stopped"
