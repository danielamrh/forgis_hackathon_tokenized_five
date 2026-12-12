"""Measured fingertip push/pull (RG2-FT pads): decoding, sign, zero, calibration, try peaks. Mock only."""

import struct
import threading
import time

import pytest
from fastapi.testclient import TestClient

from src.operator_ui.config import Limits, Settings
from src.operator_ui.fake_cell import FakeCell
from src.operator_ui.fingertip import FingertipFT, decode_wrench_cdr
from src.operator_ui.server import create_app
from src.operator_ui.tries import COLUMNS, TryLog


def cdr_wrench(frame: str, w):
    body = struct.pack("<iI", 5, 7)
    s = frame.encode() + b"\0"
    body += struct.pack("<I", len(s)) + s
    body += b"\0" * ((-len(body)) % 8)
    body += struct.pack("<6d", *w)
    return b"\0\1\0\0" + body


@pytest.mark.parametrize("frame", ["", "a", "rg2ft_left_fingertip", "x" * 7])
def test_decode_wrench_cdr(frame):
    w = [1.5, -2.25, 19.4, 0.01, -0.13, 0.0]
    assert decode_wrench_cdr(cdr_wrench(frame, w)) == pytest.approx(w)


def ft_with(tmp_path, left, right):
    ft = FingertipFT(tmp_path / "ft.json")
    ft.on_sample("left", left)
    ft.on_sample("right", right)
    return ft


def test_push_positive_pull_negative_after_zero(tmp_path):
    ft = ft_with(tmp_path, [0.5, 0.1, -15, 0, 0, 0], [0.3, -0.1, 15, 0, 0, 0])
    ft.tare()
    assert ft.push_pull() == pytest.approx(0.0)
    ft.on_sample("left", [3.5, 0.1, -15, 0, 0, 0]); ft.on_sample("right", [3.3, -0.1, 15, 0, 0, 0])
    assert ft.push_pull() == pytest.approx(6.0)            # default calibration: +x = push
    assert ft.grip() == pytest.approx(15.0)
    ft.on_sample("left", [-1.5, 0.1, -15, 0, 0, 0]); ft.on_sample("right", [-1.7, -0.1, 15, 0, 0, 0])
    assert ft.push_pull() == pytest.approx(-4.0)


def test_calibrate_finds_axis_and_sign_so_pull_is_negative(tmp_path):
    # this gripper: pulling shows up on +y of the left pad and -y of the right pad
    ft = ft_with(tmp_path, [0, 0, -15, 0, 0, 0], [0, 0, 15, 0, 0, 0])

    def pull_by_hand():
        time.sleep(0.4)
        for _ in range(30):
            ft.on_sample("left", [0.2, 4.0, -15, 0, 0, 0]); ft.on_sample("right", [-0.1, -3.0, 15, 0, 0, 0])
            time.sleep(0.02)
    threading.Thread(target=pull_by_hand).start()
    res = ft.calibrate(seconds=1.5)
    assert res["left"]["axis"] == 1 and res["left"]["sign"] == -1
    assert res["right"]["axis"] == 1 and res["right"]["sign"] == 1
    assert ft.push_pull() == pytest.approx(-7.0)             # the same pull now reads negative
    assert (tmp_path / "ft.json").exists() and ft.status()["calibrated"]
    again = FingertipFT(tmp_path / "ft.json")                # survives a restart
    assert again.calib["left"] == {"axis": 1, "sign": -1}


def test_calibrate_refuses_a_weak_pull(tmp_path):
    ft = ft_with(tmp_path, [0, 0, -15, 0, 0, 0], [0, 0, 15, 0, 0, 0])
    with pytest.raises(ValueError, match="pull harder"):
        ft.calibrate(seconds=0.3)


def test_try_keeps_peak_push_and_pull_and_migrates_old_csv(tmp_path):
    p = tmp_path / "tries.csv"
    p.write_text("timestamp,label,step_reached,peak_force_n,retries,recoveries,duration_s,success,note,by\n"
                 "2026-12-12T10:00:00,old,insert,3.0,0,0,10.0,1,,x\n")
    t = TryLog(p)
    t.start("a")
    for v in (1.0, 6.5, -2.0, -9.25, 3.0):
        t.note_push_pull(v)
    assert t.live()["peak_push_n"] == 6.5
    assert t.live()["peak_pull_n"] in (-9.2, -9.3)            # -9.25 rounded
    row = t.end(True)
    assert row["peak_push_n"] == "6.5" and row["peak_pull_n"] in ("-9.2", "-9.3")
    lines = p.read_text().splitlines()
    assert lines[0].split(",") == COLUMNS and len(lines) == 3   # header rewritten, old row kept, new row added


@pytest.fixture
def app_env(tmp_path, monkeypatch):
    monkeypatch.setattr("src.operator_ui.config.LIMITS_FILE", tmp_path / "limits.json")
    monkeypatch.setattr("src.operator_ui.robot.LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr("src.operator_ui.robot.poses_file", lambda mock: tmp_path / "p.yaml")
    monkeypatch.setattr("src.operator_ui.robot.tries_file", lambda mock: tmp_path / "t.csv")
    monkeypatch.setattr("src.operator_ui.robot.fingertip_file", lambda mock: tmp_path / "ft.json")

    def make(read_only=False):
        cell = FakeCell()
        c = TestClient(create_app(Settings(mock=True, read_only=read_only, limits=Limits()), cell))
        t0 = time.time()
        while not c.get("/api/status").json()["fingertip"]["available"]:
            assert time.time() - t0 < 5
            time.sleep(0.05)
        return c, cell
    return make


def test_mock_stuck_cable_reads_as_pull(app_env):
    c, cell = app_env()
    assert c.post("/api/control/take", json={"client": "A", "name": "a"}).status_code == 200
    assert c.post("/api/fingertip/zero", json={"client": "A"}).status_code == 200
    cell.inject("cable_stuck")
    cell.tcp_pose[2] += 0.002                                # 2 mm away from the snag: 6 N pull
    time.sleep(0.2)
    pp = c.get("/api/status").json()["fingertip"]["push_pull_n"]
    assert pp == pytest.approx(-6.0, abs=0.6)


def test_fingertip_actions_in_monitor_mode_send_nothing(app_env):
    c, cell = app_env(read_only=True)
    assert c.post("/api/fingertip/zero", json={"client": "A"}).status_code == 200
    assert [x for x in cell.calls if x != "stop"] == []


def test_fingertip_zero_needs_driver_in_control_mode(app_env):
    c, _ = app_env()
    c.post("/api/control/take", json={"client": "A", "name": "a"})
    r = c.post("/api/fingertip/zero", json={"client": "B"})
    assert r.status_code == 403


def test_flip_inverts_and_is_saved(tmp_path):
    ft = ft_with(tmp_path, [0, 0, -15, 0, 0, 0], [0, 0, 15, 0, 0, 0])
    ft.tare()
    ft.on_sample("left", [-2.0, 0, -15, 0, 0, 0]); ft.on_sample("right", [-2.0, 0, 15, 0, 0, 0])
    assert ft.push_pull() == pytest.approx(-4.0)            # the plug pressed down read as pull
    ft.flip("test")
    assert ft.push_pull() == pytest.approx(4.0)             # now a push
    again = FingertipFT(tmp_path / "ft.json")
    assert again.calib["left"]["sign"] == -1 and again.calib["calibrated"]


def test_flip_in_monitor_mode_sends_nothing(app_env):
    c, cell = app_env(read_only=True)
    assert c.post("/api/fingertip/flip", json={"client": "A"}).status_code == 200
    assert c.get("/api/status").json()["fingertip"]["axes"]["left"] == "-x"
    assert [x for x in cell.calls if x != "stop"] == []


def test_grip_reads_zero_when_open_and_empty(tmp_path):
    ft = ft_with(tmp_path, [0, 0, -6.5, 0, 0, 0], [0, 0, 7.1, 0, 0, 0])    # offsets of an empty gripper
    assert ft.grip() == pytest.approx(6.8)                                  # what the screenshot showed
    ft.update_grip_zero()
    assert ft.grip() == pytest.approx(0.0)
    ft.on_sample("left", [0, 0, -21.5, 0, 0, 0]); ft.on_sample("right", [0, 0, 22.1, 0, 0, 0])
    assert ft.grip() == pytest.approx(15.0)                                 # real squeeze, offset removed
