"""Operator UI backend tests in mock mode (no robot): python -m pytest tests -q"""

import threading
import time

import pytest
from fastapi.testclient import TestClient

from src.operator_ui.config import Limits, Settings
from src.operator_ui.fake_cell import FakeCell
from src.operator_ui.server import create_app


@pytest.fixture
def env(tmp_path, monkeypatch):
    monkeypatch.setattr("src.operator_ui.config.LIMITS_FILE", tmp_path / "limits.json")
    monkeypatch.setattr("src.operator_ui.robot.LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr("src.operator_ui.robot.SNAP_DIR", tmp_path / "snaps")
    monkeypatch.setattr("src.operator_ui.robot.poses_file", lambda mock: tmp_path / ("poses_mock.yaml" if mock else "poses.yaml"))
    monkeypatch.setattr("src.operator_ui.robot.tries_file", lambda mock: tmp_path / ("tries_mock.csv" if mock else "tries.csv"))
    monkeypatch.setattr("src.operator_ui.robot.vision_dir", lambda mock: tmp_path / ("vision_mock" if mock else "vision"))
    cell = FakeCell()
    s = Settings(mock=True, limits=Limits())
    app = create_app(s, cell)
    c = TestClient(app)
    wait(lambda: c.get("/api/status").json()["connected"])
    c.tmp = tmp_path
    return c, cell, app


def wait(cond, timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.05)
    raise AssertionError("condition not met in time")


def drive(c, cid="A", name="Alice"):
    assert c.post("/api/control/take", json={"client": cid, "name": name}).status_code == 200
    assert c.post("/api/ack", json={"client": cid}).status_code == 200


def status(c, cid="A"):
    return c.get(f"/api/status?client={cid}").json()


def test_status_starts_disabled_and_enable_makes_ready(env):
    c, cell, _ = env
    assert status(c)["status"]["code"] == "disabled"
    drive(c)
    assert c.post("/api/enable", json={"client": "A", "on": True}).status_code == 200
    wait(lambda: status(c)["status"]["code"] == "ready")


def test_viewer_cannot_move_but_can_stop(env):
    c, cell, _ = env
    drive(c)
    r = c.post("/api/jog", json={"client": "B", "axis": "x", "step": 5})
    assert r.status_code == 403 and "Alice is driving" in r.json()["error"]
    assert c.post("/api/stop", json={"client": "B"}).status_code == 200


def test_takeover_needs_force(env):
    c, _, _ = env
    drive(c)
    r = c.post("/api/control/take", json={"client": "B", "name": "Bob"})
    assert r.status_code == 409
    r = c.post("/api/control/take", json={"client": "B", "name": "Bob", "force": True})
    assert r.status_code == 200 and "Alice" in r.json()["result"]
    assert status(c, "A")["lock"]["you_are_driver"] is False


def test_first_move_needs_estop_ack(env):
    c, _, _ = env
    c.post("/api/control/take", json={"client": "A", "name": "Alice"})
    r = c.post("/api/enable", json={"client": "A", "on": True})
    assert r.status_code == 428 and r.json()["code"] == "need_ack"


def test_jog_5mm_moves_tool(env):
    c, cell, _ = env
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    x0 = cell.tcp_pose[0]
    assert c.post("/api/jog", json={"client": "A", "axis": "x", "step": 5, "speed": 0.05}).status_code == 200
    wait(lambda: status(c)["busy"] is None and abs(cell.tcp_pose[0] - x0 - 0.005) < 1e-6)


def test_jog_limits_and_z_floor(env):
    c, cell, _ = env
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    assert c.post("/api/jog", json={"client": "A", "axis": "x", "step": 50}).status_code == 409
    assert c.post("/api/zfloor", json={"client": "A", "action": "set"}).status_code == 200
    r = c.post("/api/jog", json={"client": "A", "axis": "z", "step": -5})
    assert r.status_code == 409 and "floor" in r.json()["error"]


def test_speed_is_clamped(env):
    c, cell, app = env
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    seen = {}
    orig = cell.move_l
    cell.move_l = lambda pose, speed=0.0, acceleration=0.0: seen.setdefault("v", speed) and orig(pose, speed)
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 1, "speed": 5.0})
    wait(lambda: "v" in seen)
    assert seen["v"] <= 0.05


def test_stop_interrupts_move_and_busy_refuses_second_move(env):
    c, cell, _ = env
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 10, "speed": 0.002})  # 5 s move
    wait(lambda: status(c)["busy"])
    r = c.post("/api/jog", json={"client": "A", "axis": "y", "step": 1})
    assert r.status_code == 409 and "busy" in r.json()["error"]
    assert c.post("/api/stop", json={"client": "A"}).status_code == 200
    wait(lambda: status(c)["busy"] is None)
    assert status(c)["last_error"]["text"] == "Stopped by STOP."


def test_protective_stop_then_recover_to_ready(env):
    c, cell, _ = env
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    c.post("/api/mock/inject", json={"fault": "protective_stop"})
    wait(lambda: status(c)["status"]["code"] == "protective_stop")
    st = status(c)["status"]
    assert st["level"] == "red" and "Recover" in st["next"]
    assert c.post("/api/jog", json={"client": "A", "axis": "x", "step": 1}).status_code == 409
    assert c.post("/api/recover", json={"client": "A"}).status_code == 200
    wait(lambda: status(c)["status"]["code"] == "ready")


def test_classify_protective_is_not_estop():
    from src.operator_ui.robot import classify
    assert classify(True, False, "protective_stop", None)["code"] == "protective_stop"
    assert classify(True, False, "emergency_stop", None)["code"] == "estop"
    assert classify(True, False, "ready", "jog +X 5 mm")["level"] == "blue"
    assert classify(False, False, "ready", None)["code"] == "disconnected"


def test_estop_then_recover(env):
    c, cell, _ = env
    drive(c)
    cell.inject("estop")
    wait(lambda: status(c)["status"]["code"] == "estop")
    assert c.post("/api/recover", json={"client": "A"}).status_code == 200
    wait(lambda: status(c)["status"]["code"] == "ready")


def test_disconnect_shows_grey_and_blocks_motion(env):
    c, cell, _ = env
    drive(c)
    cell.inject("disconnect")
    wait(lambda: status(c)["status"]["code"] == "disconnected")
    assert c.post("/api/jog", json={"client": "A", "axis": "x", "step": 1}).status_code == 409
    cell.inject("reconnect")
    wait(lambda: status(c)["connected"])


def test_every_action_is_logged(env):
    c, cell, app = env
    drive(c)
    c.post("/api/stop", json={"client": "A"})
    actions = [a["action"] for a in status(c)["actions"]]
    assert "take control" in actions and "STOP" in actions
    assert app.state.robot._log_path.exists()


def test_camera_frames_served(env):
    c, _, _ = env
    wait(lambda: c.get("/api/camera/cam1.jpg").status_code == 200)
    assert c.get("/api/camera/cam1.jpg").headers["content-type"] == "image/jpeg"


# ----------------------------------------------------------------------------- phase 2

def ready(c):
    drive(c)
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")


def test_save_pose_and_go_back(env):
    c, cell, _ = env
    ready(c)
    assert c.post("/api/poses/save", json={"client": "A", "name": "port_A"}).status_code == 200
    assert (c.tmp / "poses_mock.yaml").exists() and not (c.tmp / "poses.yaml").exists()
    c.post("/api/jog", json={"client": "A", "axis": "x", "step": 10, "speed": 0.05})
    wait(lambda: status(c)["busy"] is None and status(c)["tcp_mm"][0] == 310.0)
    pv = c.get("/api/poses/preview?name=port_A").json()["result"]
    assert pv["distance_mm"] == pytest.approx(10, abs=0.1)
    assert c.post("/api/poses/goto", json={"client": "A", "name": "port_A"}).status_code == 200
    wait(lambda: status(c)["busy"] is None and abs(cell.tcp_pose[0] - 0.30) < 1e-6)
    assert [p["name"] for p in status(c)["poses"]] == ["port_A"]


def test_pose_rules(env):
    c, cell, _ = env
    ready(c)
    assert c.post("/api/poses/save", json={"client": "A", "name": "bad name!"}).status_code == 409
    assert c.post("/api/poses/save", json={"client": "B", "name": "port_B"}).status_code == 403  # viewer
    assert c.post("/api/poses/goto", json={"client": "A", "name": "nope"}).status_code == 409
    c.post("/api/poses/save", json={"client": "A", "name": "low"})
    c.post("/api/jog", json={"client": "A", "axis": "z", "step": 10, "speed": 0.05})
    wait(lambda: status(c)["busy"] is None and status(c)["tcp_mm"][2] == 260.0)
    c.post("/api/zfloor", json={"client": "A", "action": "set"})          # floor at 260 mm
    r = c.post("/api/poses/goto", json={"client": "A", "name": "low"})    # pose at 250 mm
    assert r.status_code == 409 and "floor" in r.json()["error"]
    assert c.post("/api/poses/delete", json={"client": "A", "name": "low"}).status_code == 200


def test_goto_refused_in_freedrive(env):
    c, cell, _ = env
    ready(c)
    c.post("/api/poses/save", json={"client": "A", "name": "home"})
    c.post("/api/freedrive", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "freedrive")
    r = c.post("/api/poses/goto", json={"client": "A", "name": "home"})
    assert r.status_code == 409 and "Freedrive" in r.json()["error"]


def test_try_log_and_counters(env):
    c, cell, _ = env
    ready(c)
    assert c.post("/api/tries/start", json={"client": "A", "label": "t1"}).status_code == 200
    assert c.post("/api/tries/start", json={"client": "A"}).status_code == 409   # one at a time
    c.post("/api/tries/step", json={"client": "A", "step": "insert"})
    cell.inject("protective_stop")
    wait(lambda: status(c)["status"]["code"] == "protective_stop")
    c.post("/api/recover", json={"client": "A"})
    wait(lambda: status(c)["status"]["code"] == "ready")
    row = c.post("/api/tries/end", json={"client": "A", "success": False, "note": "jam"}).json()["result"]
    assert row["step_reached"] == "insert" and row["recoveries"] == "1" and row["success"] == "0"
    c.post("/api/tries/start", json={"client": "A", "label": "t2"})
    c.post("/api/tries/end", json={"client": "A", "success": True})
    k = status(c)["counters"]
    assert k["tries"] == 2 and k["successes"] == 1 and k["success_rate"] == 50 and k["recoveries"] == 1
    text = (c.tmp / "tries_mock.csv").read_text()
    assert text.startswith("timestamp,label,step_reached,peak_force_n") and "jam" in text


def test_peak_force_is_tared():
    from src.operator_ui.tries import TryLog
    import tempfile, pathlib
    t = TryLog(pathlib.Path(tempfile.mkdtemp()) / "t.csv")
    t.start("x")
    t.track_force([0.7, -2.2, -4.7])       # resting offset: becomes the zero
    t.track_force([0.7, -2.2, -4.8])
    assert t.live()["peak_force_n"] < 0.2
    t.track_force([0.7, -2.2, -16.7])      # 12 N push
    assert abs(t.live()["peak_force_n"] - 12.0) < 0.01


# ----------------------------------------------------------------------------- phase 3

def seeded(c, cell, scale=0.05):
    cell.time_scale = scale
    ready(c)
    assert c.post("/api/mock/seed", json={}).status_code == 200


def run_and_wait(c, timeout=30, **body):
    r = c.post("/api/skills/run", json={"client": "A", **body})
    assert r.status_code == 200, r.json()
    wait(lambda: status(c)["skill"]["result"] is not None and not status(c)["busy"], timeout)
    return status(c)


def test_full_run_succeeds_with_spiral_recovery(env):
    c, cell, _ = env
    seeded(c, cell)
    s = run_and_wait(c, kind="full")
    sk = s["skill"]
    assert sk["result"] == "success"
    assert all(p["state"] == "done" for p in sk["plan"]) and len(sk["plan"]) == 14
    insert_a = next(p for p in sk["plan"] if p["end"] == "A" and p["step"] == "insert")
    assert insert_a["attempt"] == 2                                  # jammed once, spiral found the hole
    assert any(e["kind"] == "recovery" for e in sk["events"])
    row = s["tries_recent"][0]
    assert row["success"] == "1" and row["retries"] == "1" and float(row["peak_force_n"]) > 15


def test_stop_aborts_skill_without_retry(env):
    c, cell, _ = env
    seeded(c, cell, scale=0.5)
    c.post("/api/skills/run", json={"client": "A", "kind": "full"})
    wait(lambda: status(c)["skill"]["running"])
    time.sleep(0.5)
    assert c.post("/api/stop", json={"client": "B"}).status_code == 200   # even a viewer can STOP
    wait(lambda: not status(c)["busy"], 10)
    s = status(c)
    assert s["skill"]["result"] == "stopped"
    assert s["tries_recent"][0]["success"] == "0" and "stopped" in s["tries_recent"][0]["note"]
    assert s["last_error"]["text"] == "Stopped by STOP."


def test_protective_stop_during_insert_is_recovered(env):
    c, cell, app = env
    seeded(c, cell, scale=0.3)
    c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "B", "step": "insert"})
    wait(lambda: (status(c)["skill"]["current"] or {}).get("step") == "insert")
    time.sleep(0.3)
    cell.inject("protective_stop")
    wait(lambda: not status(c)["busy"], 30)
    s = status(c)
    assert s["skill"]["result"] == "success", s["skill"]["events"]
    assert any("protective stop" in a["action"] for a in app.state.robot.actions)
    assert s["tries_recent"][0]["recoveries"] == "1"


def test_missing_poses_fail_with_clear_message(env):
    c, cell, _ = env
    cell.time_scale = 0.05
    ready(c)
    s = run_and_wait(c, kind="end", end="A")
    assert s["skill"]["result"] == "failed"
    assert "teach these poses first" in s["last_error"]["text"]


def test_skill_rules(env):
    c, cell, _ = env
    seeded(c, cell)
    assert c.post("/api/skills/run", json={"client": "B", "kind": "full"}).status_code == 403   # viewer
    assert c.post("/api/skills/run", json={"client": "A", "kind": "step", "end": "C", "step": "insert"}).status_code == 409
    c.post("/api/control/take", json={"client": "C", "name": "Cleo", "force": True})
    r = c.post("/api/skills/run", json={"client": "C", "kind": "full"})
    assert r.status_code == 428                                           # new driver must confirm the e-stop


def test_record_and_teleop(env):
    c, cell, _ = env
    ready(c)
    assert c.post("/api/record/start", json={"client": "A", "task": ""}).status_code == 409
    assert c.post("/api/record/start", json={"client": "A", "task": "insert SC end B"}).status_code == 200
    wait(lambda: status(c)["record"]["recording"])
    assert c.post("/api/record/stop", json={"client": "A", "outcome": "success"}).status_code == 200
    wait(lambda: not status(c)["record"]["recording"])
    assert status(c)["record"]["last"]["outcome"] == "success"
    assert c.post("/api/jog/start", json={"client": "A", "gripper_force": 20}).status_code == 200
    wait(lambda: status(c)["jog"]["on"])
    r = c.post("/api/jog", json={"client": "A", "axis": "x", "step": 1})
    assert r.status_code == 409 and "Teleop" in r.json()["error"]
    c.post("/api/stop", json={"client": "A"})                             # STOP also ends teleop
    wait(lambda: not status(c)["jog"]["on"])


def test_no_teleop_device_message(env):
    c, cell, _ = env
    cell.teleop_device = None
    ready(c)
    r = c.post("/api/jog/start", json={"client": "A"})
    assert r.status_code == 409 and "SpaceMouse" in r.json()["error"]


def test_spiral_only_advances_after_a_jam():
    from src.operator_ui.skills import spiral_offset
    assert spiral_offset(1, 0.5) == (0.0, 0.0)
    assert spiral_offset(2, 0.5) == (0.0005, 0.0)


def test_trace_notes_attach_to_their_step(env):
    c, cell, _ = env
    seeded(c, cell)
    s = run_and_wait(c, kind="end", end="A")
    insert_a = next(p for p in s["skill"]["plan"] if p["step"] == "insert")
    locate = next(p for p in s["skill"]["plan"] if p["step"] == "locate")
    assert "spiral" in insert_a["note"] or "force limit" in insert_a["note"]
    assert "taught poses" in locate["note"]


# ----------------------------------------------------------------------------- monitor mode

def test_monitor_mode_sends_nothing(tmp_path, monkeypatch):
    monkeypatch.setattr("src.operator_ui.config.LIMITS_FILE", tmp_path / "limits.json")
    monkeypatch.setattr("src.operator_ui.robot.LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr("src.operator_ui.robot.poses_file", lambda mock: tmp_path / "p.yaml")
    monkeypatch.setattr("src.operator_ui.robot.tries_file", lambda mock: tmp_path / "t.csv")
    cell = FakeCell()
    cell.mode = "ready"
    c = TestClient(create_app(Settings(mock=True, read_only=True, limits=Limits()), cell))
    wait(lambda: c.get("/api/status").json()["connected"])
    assert c.get("/api/status").json()["read_only"] is True
    body = {"client": "A", "name": "Dai-Thang"}
    assert c.post("/api/control/take", json=body).status_code == 403
    for path, extra in [("/api/jog", {"axis": "x", "step": 1}), ("/api/enable", {"on": True}),
                        ("/api/gripper", {"action": "open"}), ("/api/freedrive", {"on": True}),
                        ("/api/skills/run", {"kind": "full"}), ("/api/record/start", {"task": "x"}),
                        ("/api/jog/start", {}), ("/api/poses/save", {"name": "home"}),
                        ("/api/zfloor", {"action": "set"}), ("/api/recover", {}),
                        ("/api/remote/go", {"pose": [0.3, -0.2, 0.25, 1, 0, 0, 0]})]:
        r = c.post(path, json={**body, **extra})
        assert r.status_code == 403 and r.json()["code"] == "read_only", path
    # the robot service refuses too, even if an endpoint forgot the check
    from src.operator_ui.robot import Refused
    with pytest.raises(Refused):
        c.app.state.robot.jog("x", "x", 1)
    commands = [x for x in cell.calls if x != "stop"]
    assert commands == [], commands                      # only reads reached the cell
    assert c.post("/api/stop", json=body).status_code == 200   # STOP stays available
    wait(lambda: c.get("/api/camera/cam1.jpg").status_code == 200)


# ----------------------------------------------------------------------------- tilted ports / holders

def test_insert_follows_a_tilted_axis():
    from src.operator_ui.skills import insert_waypoints
    approach = [0.40, -0.10, 0.20, 1, 0, 0, 0]
    target = [0.42, -0.10, 0.18, 1, 0, 0, 0]            # 45° tilted, 28.3 mm long
    pts = insert_waypoints(approach, target, 1.0)
    assert len(pts) == 29
    assert pts[-1][:3] == pytest.approx(target[:3])
    for p in pts:                                          # every point lies on the line (x - 0.40 == 0.20 - z)
        assert (p[0] - 0.40) == pytest.approx(0.20 - p[2], abs=1e-9)
        assert p[1] == pytest.approx(-0.10)


def test_spiral_offset_is_perpendicular_to_the_axis():
    import math
    from src.operator_ui.skills import perpendicular_offset
    for approach, target in [([0, 0, 0.2], [0, 0, 0.1]),        # vertical (SC adapter)
                             ([0, 0, 0.2], [0.02, 0, 0.18]),    # 45° (tilted holder)
                             ([0, 0, 0.2], [0.03, 0.01, 0.2])]: # horizontal (SFP cage from the side)
        axis = [t - s for s, t in zip(approach, target)]
        assert perpendicular_offset(approach, target, 1, 0.5) == [0.0, 0.0, 0.0]
        for k in range(2, 8):
            off = perpendicular_offset(approach, target, k, 0.5)
            assert abs(sum(a * o for a, o in zip(axis, off))) < 1e-12
            assert math.sqrt(sum(o * o for o in off)) > 0.0004


def test_vertical_port_offsets_are_plain_xy():
    from src.operator_ui.skills import perpendicular_offset
    a, t = [0.4, -0.1, 0.135], [0.4, -0.1, 0.12]
    assert perpendicular_offset(a, t, 2, 0.5) == pytest.approx([0.0005, 0.0, 0.0])
    assert perpendicular_offset(a, t, 3, 0.5) == pytest.approx([0.0, 0.0005, 0.0])


# ----------------------------------------------------------------------------- Remote tab

def test_remote_check_and_go(env):
    c, cell, _ = env
    ready(c)
    cur = status(c)["tcp_pose"]
    near = list(cur); near[0] += 0.03                                      # 30 mm
    far = list(cur); far[0] += 0.2                                         # 200 mm
    chk = c.post("/api/remote/check", json={"pose": near}).json()["result"]
    assert chk["ok"] and chk["distance_mm"] == pytest.approx(30, abs=0.5)
    bad = c.post("/api/remote/check", json={"pose": far}).json()["result"]
    assert not bad["ok"] and "Too far" in bad["reasons"][0]
    assert c.post("/api/remote/go", json={"client": "A", "pose": far}).status_code == 409
    assert c.post("/api/remote/go", json={"client": "B", "pose": near}).status_code == 403   # viewer
    assert c.post("/api/remote/go", json={"client": "A", "pose": near, "speed": 0.05}).status_code == 200
    wait(lambda: status(c)["busy"] is None and abs(cell.tcp_pose[0] - near[0]) < 1e-6)


def test_remote_rotation_and_floor_limits(env):
    c, cell, _ = env
    ready(c)
    import math
    cur = status(c)["tcp_pose"]
    a = math.radians(45)                                                   # 45° about z: over the 30° limit
    q = [math.cos(a / 2) * cur[3] - math.sin(a / 2) * cur[4], math.cos(a / 2) * cur[4] + math.sin(a / 2) * cur[3],
         math.cos(a / 2) * cur[5] + math.sin(a / 2) * cur[6], math.cos(a / 2) * cur[6] - math.sin(a / 2) * cur[5]]
    r = c.post("/api/remote/check", json={"pose": cur[:3] + q}).json()["result"]
    assert not r["ok"] and "Turns too much" in r["reasons"][0]
    c.post("/api/zfloor", json={"client": "A", "action": "set"})
    low = list(cur); low[2] -= 0.01
    r = c.post("/api/remote/check", json={"pose": low}).json()["result"]
    assert not r["ok"] and "floor" in r["reasons"][0]
    assert c.post("/api/remote/check", json={"pose": [1, 2]}).json()["result"]["ok"] is False


def test_remote_go_needs_estop_ack(env):
    c, _, _ = env
    c.post("/api/control/take", json={"client": "A", "name": "Alice"})
    c.post("/api/ack", json={"client": "A"})
    c.post("/api/enable", json={"client": "A", "on": True})
    wait(lambda: status(c)["status"]["code"] == "ready")
    c.post("/api/control/take", json={"client": "C", "name": "Cleo", "force": True})
    cur = status(c)["tcp_pose"]; near = list(cur); near[1] += 0.01
    assert c.post("/api/remote/go", json={"client": "C", "pose": near}).status_code == 428


def test_modbus_gripper_error_is_plain():
    from cell_api import CellError
    from src.operator_ui.robot import plain_error
    e = CellError("close failed: Modbus exception response: ExceptionResponse(dev_id=65, function_code=144, exception_code=4)")
    assert plain_error(e).startswith("Gripper refused the command")
