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


# ----- force from the fingertips, limit in every direction, tug test
def log(app):
    return " | ".join(a["action"] for a in app.state.robot.actions)


def test_tug_test_feels_the_latch_even_with_a_reversed_sign(env):
    c, cell, app = env
    seeded(c, cell)
    real = cell.fingertip_wrench
    cell.fingertip_wrench = lambda: tuple([-w[0], *w[1:]] for w in real())
    s = insert_b(c)
    text = log(app)
    assert s["skill"]["result"] == "success", texts(s)
    assert "force from the fingertip sensors" in text and "on the face" in text and ", latched" in text
    assert math.dist(cell.tcp_pose[:3], (0.4006, 0.0006, 0.120)) < 1e-4       # pushed back in after the tug


def test_a_plug_that_does_not_latch_is_reported(env):
    c, cell, app = env
    seeded(c, cell)
    del cell.holes[1]["latch_z"]                                              # found next to the taught place: felt the face
    assert insert_b(c)["skill"]["result"] == "success"
    assert "NO latch felt" in log(app)
    run_and_wait(c, 30, kind="step", end="B", step="verify")
    assert "seated by position only, NO latch felt" in log(app)


def test_a_shifted_motor_estimate_is_not_a_contact(env):
    c, cell, app = env
    seeded(c, cell)
    cell.holes[1].update(x=0.4, y=0.0, freed=True)
    real = cell.state

    def state():
        st = real()
        if cell.tcp_pose[2] < 0.126:
            st["extras"]["estimated_tcp_wrench_0"] += 50.0                    # more than the old limits of 15 and 40 N
        return st
    cell.state = state
    assert insert_b(c)["skill"]["result"] == "success"
    assert "opening found" in log(app) and "stuck" not in log(app)


def test_the_arm_stops_when_the_fingertips_fall_silent(env):
    c, cell, app = env
    seeded(c, cell, scale=0.3)
    cell.holes[1].update(x=0.4, y=0.0, freed=True)
    c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "B", "step": "insert"})
    wait(lambda: "opening found" in log(app), 20)

    def silent():
        raise OSError("gone")
    cell.fingertip_wrench = silent
    wait(lambda: not status(c)["busy"], 20)
    assert status(c)["skill"]["result"] == "failed" and cell.tcp_pose[2] > 0.1205


def test_starts_above_the_port_when_the_approach_pose_is_already_inside(env):
    c, cell, app = env
    seeded(c, cell)
    poses = app.state.robot.poses
    for name, z in (("via_B", 0.160), ("approach_port_B", 0.125)):
        tcp = [0.40, 0.0, z, 1.0, 0.0, 0.0, 0.0]
        poses.save(name, cell._joints_from_tcp(tcp), tcp, "test")
    went = []
    real = cell.move_l
    cell.move_l = lambda pose, **k: (went.append(pose[2]), real(pose, **k))[1]
    s = insert_b(c)
    assert s["skill"]["result"] == "success", texts(s)
    assert went[0] == 0.160 and went[1] > 0.131


def test_a_plug_beside_the_port_is_not_taken_for_inserted(env):
    """13 Dec, port B: all the way down in free air, and the mission went on."""
    c, cell, app = env
    seeded(c, cell)
    cell.holes = []
    s = insert_b(c)
    assert s["skill"]["result"] == "failed" and "BESIDE the port" in s["last_error"]["text"]


def test_a_plug_that_slipped_a_little_ends_a_few_mm_early(env):
    """13 Dec, port B: in at 16 of 19 mm, three wiggles, and then it was pulled out again."""
    c, cell, app = env
    seeded(c, cell)
    cell.holes[1].update(x=0.4, y=0.0, detent_z=0.1235)
    real = cell._contact_limit

    def never_freed(pose):
        cell.holes[1].pop("freed", None)
        return real(pose)
    cell._contact_limit = never_freed
    s = insert_b(c)
    assert s["skill"]["result"] == "success", texts(s)
    assert "wiggle 3/3" in log(app) and "taken as the end" in log(app)
