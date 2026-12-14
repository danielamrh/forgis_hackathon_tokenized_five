"""The mission (orchestrator.py) with the simulated arm: python -m pytest tests/test_mission.py -q"""

import math
import time

from tests.test_operator_ui import env, ready, seeded, status, wait  # noqa: F401


def start(c, order=("A", "B"), step_mode=False):
    r = c.post("/api/mission/start", json={"client": "A", "order": list(order), "step_mode": step_mode})
    assert r.status_code == 200, r.json()


def decide(c, what):
    return c.post("/api/mission/decide", json={"client": "A", "what": what}).status_code


def mission(c):
    return status(c)["mission"]


def settled(c, timeout=90):
    wait(lambda: mission(c)["choices"] or not mission(c)["running"], timeout)
    return mission(c)


def states(m):
    return {s["name"]: s["state"] for s in m["steps"]}


def test_a_then_b_and_the_way_between_stays_high(env):
    c, cell, app = env
    seeded(c, cell)
    way = []
    for name in ("move_l", "move_j"):
        def wrapped(*a, real=getattr(cell, name), **k):
            res = real(*a, **k)
            way.append((name, list(cell.tcp_pose)))
            return res
        setattr(cell, name, wrapped)
    start(c)
    m = settled(c)
    assert "Port A" in m["waiting"] and "no tug test" in m["waiting"]              # no entry_A: a person has to check
    assert decide(c, "skip_to_insert") == 409
    way.clear()
    assert decide(c, "continue") == 200
    m = settled(c)
    assert m["result"] == "success", (m, status(c)["last_error"])
    assert set(states(m).values()) == {"done"} and [s["name"] for s in m["steps"]][5] == "GO_B"
    a, b = cell.tcp_pose, app.state.robot.poses.get("port_B")["tcp_pose"]
    assert a[2] > 0.27 and math.dist(a[:2], b[:2]) < 0.002                        # let go of B and rose
    sideways = [p for (_, o), (_, p) in zip(way, way[1:]) if math.dist(o[:2], p[:2]) > 0.05]
    assert sideways and all(p[2] > 0.27 for p in sideways)


def test_step_mode_waits_and_stop_ends_it(env):
    c, cell, _ = env
    seeded(c, cell)
    start(c, ["B"], step_mode=True)
    m = settled(c)
    assert states(m)["GO_B"] == "done" and states(m)["PULL_B"] == "pending" and m["choices"] == ["continue", "abort"]
    assert not status(c)["busy"]                                                   # a person may jog now
    decide(c, "continue")
    assert states(settled(c))["PULL_B"] == "done"
    c.post("/api/stop", json={"client": "B"})
    wait(lambda: not mission(c)["running"])
    assert mission(c)["result"] == "stopped"


def test_stop_during_a_step(env):
    c, cell, _ = env
    seeded(c, cell, scale=0.5)
    start(c, ["B"])
    wait(lambda: cell.moving)
    c.post("/api/stop", json={"client": "B"})
    wait(lambda: not mission(c)["running"])
    assert mission(c)["result"] == "stopped"
    at = list(cell.tcp_pose)
    time.sleep(0.5)
    assert cell.tcp_pose == at


def test_failed_pull_then_plug_placed_by_hand(env):
    c, cell, app = env
    seeded(c, cell)
    real = cell.gripper_move
    cell.gripper_move = lambda width, force: {**real(0.0005, force), "holding": False}       # closes on nothing
    start(c, ["B"])
    m = settled(c)
    assert states(m)["PULL_B"] == "failed" and m["choices"] == ["retry", "skip_to_insert", "abort"], m
    cell.gripper_move = real
    cell.gripper_open()
    cell.gripper_move(0.006, 20)
    decide(c, "skip_to_insert")
    m = settled(c)
    assert m["result"] == "success" and states(m)["CARRY_B"] == "done", (m, status(c)["last_error"])


def test_missing_poses_and_a_second_start_are_refused(env):
    c, cell, _ = env
    cell.time_scale = 0.05
    ready(c)
    r = c.post("/api/mission/start", json={"client": "A"})
    assert r.status_code == 409 and "approach_start_A" in r.json()["error"]
    seeded(c, cell)
    start(c, ["B"], step_mode=True)
    settled(c)
    assert c.post("/api/mission/start", json={"client": "A", "order": ["B"]}).status_code == 409
    decide(c, "abort")
    wait(lambda: not mission(c)["running"])
    assert mission(c)["result"] == "aborted"


def test_estimate_jumps_do_not_stop_the_pick_up_but_a_touch_does(env):
    """13 Dec on the real arm: 32 to 82 N in free air at the start of the grasp, nothing touched."""
    c, cell, app = env
    seeded(c, cell)
    real = cell.state

    def state():
        st = real()
        if cell.moving:
            st["extras"]["estimated_tcp_wrench_0"] += 90.0
        return st
    cell.state = state
    start(c, ["B"], step_mode=True)
    settled(c)
    decide(c, "continue")
    assert states(settled(c))["PULL_B"] == "done", mission(c)
    pads = cell.fingertip_wrench
    cell.fingertip_wrench = lambda: tuple([w[0] + (20 if cell.moving and cell.tcp_pose[2] > 0.2 else 0), *w[1:]] for w in pads())
    decide(c, "continue")
    m = settled(c)
    assert states(m)["CARRY_B"] == "failed" and "force limit" in m["waiting"]


def test_motors_off_waits_for_a_person_instead_of_ending(env):
    c, cell, _ = env
    seeded(c, cell)
    start(c, ["B"], step_mode=True)
    settled(c)
    cell.enable(False)
    time.sleep(0.4)
    decide(c, "continue")
    m = settled(c)
    assert m["running"] and "Motors are off" in m["waiting"]
    cell.enable(True)
    time.sleep(0.4)
    decide(c, "retry")
    assert states(settled(c))["PULL_B"] == "done"


def test_the_terminal_command_runs_the_same_steps(env, capsys):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import mission as terminal
    c, cell, app = env
    seeded(c, cell)
    assert terminal.run(app.state.robot, "B", "", ask=lambda _: "go", pressed=lambda: False)
    out = capsys.readouterr().out
    assert "latched" in out and "Let go at port B" in out and "FAILED" not in out
    assert not terminal.run(app.state.robot, "B", "GO", ask=lambda _: "no", pressed=lambda: False)


def test_the_terminal_command_runs_both_cables_after_one_question(env, capsys):
    import mission as terminal
    c, cell, app = env
    seeded(c, cell)
    asked = []
    assert terminal.run(app.state.robot, "AB", "", ask=lambda q: asked.append(q) or "go", pressed=lambda: False, through=True)
    assert len(asked) == 2                          # at the start, and for end A: no tug test without entry_A
    assert capsys.readouterr().out.count("   done") == 10
