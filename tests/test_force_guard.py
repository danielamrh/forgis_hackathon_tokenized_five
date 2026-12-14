"""Force guard tests in mock mode (no robot): python -m pytest tests -q"""

import time

from tests.test_operator_ui import drive, env, ready, run_and_wait, seeded, status, wait  # noqa: F401


def guard(c):
    return status(c)["force_guard"]


def test_normal_jog_is_not_stopped(env):
    c, cell, _ = env
    ready(c)
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 10, "speed": 0.05})
    wait(lambda: not status(c)["busy"])
    assert guard(c)["trips"] == 0 and status(c)["last_error"] is None


def test_stuck_cable_stops_a_jog_and_the_arm_can_back_out(env):
    c, cell, _ = env
    cell.snag_n_per_mm = 8.0
    ready(c)
    x0 = cell.tcp_pose[0]
    cell.inject("cable_stuck")
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 10, "speed": 0.02})
    wait(lambda: status(c)["last_error"])
    s = status(c)
    assert s["last_error"]["text"].startswith("Stopped: force limit"), s["last_error"]
    moved = (cell.tcp_pose[0] - x0) * 1000
    assert 30 / 8 - 0.5 < moved < 8, moved                 # stopped soon after 30 N, not after the full 10 mm
    wait(lambda: guard(c)["level"] == "red")
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 5, "speed": 0.02})      # further in: stopped again
    wait(lambda: guard(c)["trips"] == 2)
    wait(lambda: not status(c)["busy"])
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": -5, "speed": 0.02})     # out: allowed
    wait(lambda: not status(c)["busy"])
    assert guard(c)["trips"] == 2 and status(c)["last_error"] is None


def test_small_jogs_cannot_hide_the_force(env):
    c, cell, _ = env
    ready(c)
    cell.inject("cable_stuck")  # 3 N per mm: each 1 mm jog alone looks harmless
    for _ in range(13):
        c.post("/api/jog", json={"client": "A", "axis": "x", "step": 1, "speed": 0.005})
        wait(lambda: not status(c)["busy"])
        time.sleep(0.15)
    assert guard(c)["trips"] >= 1


def test_stuck_cable_in_transfer_stops_backs_off_and_asks_a_person(env):
    c, cell, _ = env
    seeded(c, cell, scale=1.0)
    c.post("/api/skills/run", json={"client": "A", "kind": "end", "end": "A"})
    wait(lambda: (status(c)["skill"]["current"] or {}).get("step") == "transfer", 60)
    cell.inject("cable_stuck")
    wait(lambda: not status(c)["busy"], 20)
    time.sleep(0.3)
    s = status(c)
    assert s["skill"]["result"] == "failed"
    assert "transfer A: force limit" in s["last_error"]["text"]
    assert any("person must check" in e["text"] for e in s["skill"]["events"])
    t = s["force_guard"]["last_trip"]
    assert t["step"] == "carry" and t["stopped"] and t["sensor"] == "fingertips" and 20 < t["contact_n"] < 40
    assert s["force_guard"]["contact_n"] < t["contact_n"] - 15            # the pull was released


def test_insert_jam_is_stopped_then_found(env):
    c, cell, _ = env
    seeded(c, cell, scale=1.0)
    s = run_and_wait(c, kind="step", end="A", step="insert")
    assert s["skill"]["result"] == "success", s["skill"]["events"]
    assert s["force_guard"]["trips"] == 1 and s["force_guard"]["last_trip"]["limit_n"] == 15


def test_limits_and_zero(env):
    c, cell, _ = env
    ready(c)
    post = lambda path, **b: c.post(path, json={"client": "A", **b}).status_code
    assert post("/api/force/limit", step="insert", limit_n=20) == 200
    assert status(c)["skill"]["params"]["insert_force_n"] == 20
    assert '"insert": 20' in (c.tmp / "limits.json").read_text()
    for bad in (2, 500, "nan", "x", None):
        assert post("/api/force/limit", step="insert", limit_n=bad) in (400, 409)
    assert post("/api/force/limit", step="nope", limit_n=20) == 409
    assert c.post("/api/force/limit", json={"client": "B", "step": "insert", "limit_n": 20}).status_code == 403
    cell.contact_n = 12.0
    wait(lambda: guard(c)["contact_n"] > 11)
    assert post("/api/force/zero") == 200
    assert guard(c)["contact_n"] < 1
    cell.contact_n = 0.0                     # released right before the click: the old value must not become the zero
    assert post("/api/force/zero") == 200
    time.sleep(0.3)
    assert guard(c)["contact_n"] < 1


def test_teleop_is_displayed_but_not_stopped(env):
    c, cell, _ = env
    ready(c)
    c.post("/api/jog/start", json={"client": "A", "gripper_force": 10})
    cell.contact_n = 50.0
    wait(lambda: guard(c)["level"] == "red")
    time.sleep(0.4)
    assert "stop" not in cell.calls and guard(c)["trips"] == 0


def _moved_far_with_stale_zero(c, cell):
    """Like on C-06: the zero was taken at one pose, then the arm went far away (teleop) and the motor-current
    estimate there is off by ~117 N although nothing touches the gripper."""
    ready(c)
    wait(lambda: guard(c)["contact_n"] is not None)
    cell.tcp_pose[0] -= 0.12
    cell.tcp_pose[1] -= 0.30
    cell.est_bias_n = 117.0
    wait(lambda: (guard(c)["contact_n"] or 0) > 100)


def test_far_move_with_free_fingertips_takes_a_new_zero(env):
    c, cell, _ = env
    _moved_far_with_stale_zero(c, cell)
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 5, "speed": 0.02})
    wait(lambda: not status(c)["busy"])
    s = status(c)
    assert guard(c)["trips"] == 0 and s["last_error"] is None
    assert guard(c)["contact_n"] < 10
    assert any(a["action"] == "force zero (auto)" for a in s["actions"])


def test_no_auto_zero_while_the_fingertips_feel_a_pull(env):
    c, cell, _ = env
    cell.snag_n_per_mm = 8.0
    _moved_far_with_stale_zero(c, cell)
    cell.snag = [cell.tcp_pose[0] - 0.004, cell.tcp_pose[1], cell.tcp_pose[2]]   # a stuck cable already pulls 32 N
    wait(lambda: (status(c)["fingertip"].get("push_pull_n") or 0) < -20)          # the pads feel it
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 5, "speed": 0.02})
    wait(lambda: guard(c)["trips"] >= 1)
    wait(lambda: not status(c)["busy"])
    assert not any(a["action"] == "force zero (auto)" for a in status(c)["actions"])


def test_the_fingertip_limit_stops_the_arm_and_lets_it_back_out():
    from src.operator_ui.force_guard import ForceGuard
    stops, tip = [], [0.0]
    g = ForceGuard({"default": 30.0}, lambda: {}, lambda st: [0.0, 0.0, 0.0], lambda: stops.append(1), lambda t: None)
    g.shutdown()
    g.touch, g.touch_limit = (lambda: tip[0]), 30.0
    g.begin("default")
    tip[0] = 35.0
    g.sample({})
    assert not stops                                        # one reading is not enough
    g.sample({})
    assert stops and g.take_trip()["sensor"] == "fingertips"
    g.begin("default")                                      # starts pressed: may back out, but not press harder
    g.sample({}); g.sample({})
    assert len(stops) == 1
    tip[0] = 45.0
    g.sample({}); g.sample({})
    assert len(stops) == 2
    g.take_trip()
    tip[0] = 999.0                                          # sensors silent from the start: never allowed to move on
    g.begin("default"); g.sample({}); g.sample({})
    assert len(stops) == 3


# ---------------------------------------------------------------- measured push / pull limits (fingertips)
def test_measured_pull_limit_stops_a_jog_before_the_estimate_does(env):
    c, cell, _ = env
    cell.snag_n_per_mm = 3.0
    ready(c)
    wait(lambda: status(c)["fingertip"]["available"])
    c.post("/api/fingertip/zero", json={"client": "A"})
    r = c.post("/api/force/pplimits", json={"client": "A", "push": 10, "pull": 10})
    assert r.status_code == 200 and r.json()["result"] == {"push": 10.0, "pull": 10.0}
    cell.inject("cable_stuck")
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 10, "speed": 0.01})
    wait(lambda: status(c)["last_error"])
    s = status(c)
    t = s["force_guard"]["last_trip"]
    assert t["kind"] in ("push", "pull") and t["limit_n"] == 10.0, t        # the measured limit, not the 30 N estimate
    assert "measured" in s["last_error"]["text"]
    assert 10 <= t["contact_n"] < 25


def test_pp_limits_are_checked_saved_and_driver_only(env):
    c, cell, _ = env
    assert c.post("/api/force/pplimits", json={"client": "B", "push": 20, "pull": 30}).status_code == 403
    ready(c)
    for bad in ({"push": 2, "pull": 30}, {"push": 20, "pull": 80}, {"push": "x", "pull": 30}):
        assert c.post("/api/force/pplimits", json={"client": "A", **bad}).status_code == 409, bad
    assert c.post("/api/force/pplimits", json={"client": "A", "push": 12, "pull": 33}).status_code == 200
    g = status(c)["force_guard"]
    assert g["pp_limits"] == {"push": 12.0, "pull": 33.0}
    import json
    saved = json.loads((c.tmp / "limits.json").read_text())
    assert saved["push_stop_n"] == 12.0 and saved["pull_stop_n"] == 33.0


def test_force_history_live_rows_and_recordings(env):
    c, cell, _ = env
    ready(c)
    time.sleep(2.3)
    r = c.get("/api/force/history?since=0").json()
    assert len(r["rows"]) >= 40 and r["recording"] is None and r["recordings"] == []    # ~30 rows/s, live only
    assert {"time", "push_pull_n", "grip_n", "contact_n", "gripper_mm", "x_mm", "y_mm", "z_mm", "action", "event"} <= set(r["rows"][0])
    assert any(x["x_mm"] is not None for x in r["rows"])                                      # tool position is in it
    assert "." in r["rows"][-1]["time"]                                                       # ms in the time
    assert c.post("/api/force/rec/start", json={"client": "B"}).status_code == 403          # driver only
    rid = c.post("/api/force/rec/start", json={"client": "A"}).json()["result"]["id"]
    assert c.post("/api/force/rec/start", json={"client": "A"}).status_code == 409          # already recording
    time.sleep(1.2)
    c.post("/api/force/pplimits", json={"client": "A", "push": 14, "pull": 35})
    time.sleep(1.2)
    assert c.post("/api/force/rec/delete", json={"client": "A", "id": rid}).status_code == 409   # stop first
    res = c.post("/api/force/rec/stop", json={"client": "A"}).json()["result"]
    assert res["id"] == rid and res["rows"] >= 40
    lst = c.get("/api/force/history").json()["recordings"]
    assert [x["id"] for x in lst] == [rid] and not lst[0]["active"]
    rows = c.get(f"/api/force/history?rec={rid}").json()["rows"]
    events = [x["event"] for x in rows if x["event"]]
    assert events[0] == "recording started" and events[-1] == "recording stopped"
    assert any("push 14 N" in e for e in events)                                             # the change is in it
    assert c.get(f"/api/force/history.csv?rec={rid}").status_code == 200
    assert c.get("/api/force/history.csv?rec=../../x").status_code == 404                    # no path tricks
    assert c.post("/api/force/rec/delete", json={"client": "A", "id": rid}).status_code == 200
    assert c.get("/api/force/history").json()["recordings"] == []
    assert c.post("/api/force/rec/delete", json={"client": "A", "id": "../limits"}).status_code == 409


def test_a_skill_step_uses_its_own_fingertip_limit_not_the_jog_limit():
    """Pulling a plug out needs more than the 16 N a jog may pull; everything else keeps the limits set in the UI."""
    import time
    from types import SimpleNamespace
    from src.operator_ui.force_guard import ForceGuard

    def pulled(touch):
        stops = []
        g = ForceGuard({"default": 30.0}, lambda: {}, lambda st: [0.0, 0.0, 0.0], lambda: stops.append(1), lambda t: None,
                       measured=lambda: 0.0, pp_limits=SimpleNamespace(push_stop_n=15.0, pull_stop_n=16.0))
        g.shutdown()
        g.touch, g.touch_limit = touch, 40.0
        g.begin("default")
        g._measured = lambda: -25.0
        for _ in range(6):
            g.sample({})
            time.sleep(0.03)
        return stops, g.take_trip()
    assert pulled(lambda: 25.0) == ([], None)
    stops, trip = pulled(None)
    assert stops and trip["kind"] == "pull" and trip["limit_n"] == 16.0
