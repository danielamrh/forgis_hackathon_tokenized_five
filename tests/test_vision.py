"""Port vision: template search + pixel -> robot base calibration (mock, no robot): python -m pytest tests -q"""

import time

import cv2
import numpy as np

from src.operator_ui.vision import PortVision
from tests.test_operator_ui import env, ready, status, wait  # noqa: F401


def _scene(shift=(0, 0)):
    """A grey board with a textured 'port' whose centre moves with shift."""
    img = np.full((600, 800), 90, np.uint8)
    cx, cy = 300 + shift[0], 250 + shift[1]
    cv2.rectangle(img, (cx - 25, cy - 15), (cx + 25, cy + 15), 30, -1)
    for k in (-14, 0, 14):
        cv2.rectangle(img, (cx + k - 3, cy - 10), (cx + k + 3, cy + 10), 220, -1)
    cv2.circle(img, (cx + 20, cy - 22), 5, 200, -1)
    return img


def _jpg(img):
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()


def test_template_follows_a_moved_port(tmp_path):
    frame = {"img": _scene()}
    v = PortVision(tmp_path, lambda: _jpg(frame["img"]), lambda name: None)
    v.teach_port("port_A", 300, 250)
    frame["img"] = _scene(shift=(60, -40))                 # the board was moved
    f = v.detect()["port_A"]
    assert f["score"] > 0.8
    assert abs(f["px"][0] - 360) <= 2 and abs(f["px"][1] - 210) <= 2
    v.shutdown()


def test_flat_spot_is_refused(tmp_path):
    v = PortVision(tmp_path, lambda: _jpg(np.full((600, 800), 90, np.uint8)), lambda name: None)
    try:
        v.teach_port("port_A", 100, 100)
        raise AssertionError("a texture-less patch must be refused")
    except ValueError as e:
        assert "texture" in str(e)
    v.shutdown()


def test_homography_maps_pixels_to_the_base_plane(tmp_path):
    # camera model: x = 0.2 + u/2000, y = -0.1 - v/2000 (an overhead camera, 0.5 mm per pixel)
    v = PortVision(tmp_path, lambda: _jpg(_scene()), lambda name: {"tcp_pose": [0, 0, 0.123, 0, 0, 0, 1]} if name == "port_A" else None)
    v.size = [800, 600]
    for u, px_v in [(100, 100), (700, 120), (680, 520), (120, 500), (400, 300)]:
        v.add_point(u, px_v, [0.2 + u / 2000, -0.1 - px_v / 2000, 0.05])
    assert v.calib_status()["ok"] and v.calib_status()["rms_mm"] < 0.5
    xyz, src = v.to_base(300, 250, "port_A")
    assert abs(xyz[0] - 0.35) < 0.0005 and abs(xyz[1] + 0.225) < 0.0005
    assert xyz[2] == 0.123 and src == "taught pose"            # height from the taught pose of the same name
    xyz, src = v.to_base(300, 250, "port_B")
    assert abs(xyz[2] - 0.05) < 1e-9 and src == "calibration height"
    v.shutdown()


def test_close_points_are_refused(tmp_path):
    v = PortVision(tmp_path, lambda: None, lambda name: None)
    v.add_point(10, 10, [0.3, 0.0, 0.05])
    try:
        v.add_point(20, 20, [0.305, 0.0, 0.05])
        raise AssertionError("points closer than 20 mm must be refused")
    except ValueError as e:
        assert "20 mm" in str(e)
    v.shutdown()


def test_mock_cell_teach_calibrate_and_locate_port(env):
    """The whole flow on the mock: teach Port A in the overhead image, calibrate with 4 tool positions, read its xyz."""
    c, cell, _ = env
    ready(c)
    assert c.post("/api/mock/seed", json={}).status_code == 200
    wait(lambda: (status(c)["vision"] or {}).get("size"), 8)
    # mock overhead camera: pixel = (320 + x*400, 240 - y*400); Port A is drawn at x 400, y -100 mm
    r = c.post("/api/vision/teach", json={"client": "A", "name": "port_A", "u": 480, "v": 280})
    assert r.status_code == 200, r.json()
    for x, y in [(0.30, -0.15), (0.50, -0.15), (0.50, 0.05), (0.30, 0.05)]:
        cell.tcp_pose[0], cell.tcp_pose[1] = x, y
        wait(lambda: abs(status(c)["tcp_mm"][0] - x * 1000) < 0.5 and abs(status(c)["tcp_mm"][1] - y * 1000) < 0.5)
        r = c.post("/api/vision/point", json={"client": "A", "u": 320 + x * 400, "v": 240 - y * 400})
        assert r.status_code == 200, r.json()
    v = status(c)["vision"]
    assert v["calib"]["ok"] and v["calib"]["rms_mm"] < 1.0
    wait(lambda: next(p for p in status(c)["vision"]["ports"] if p["name"] == "port_A")["found"], 5)
    a = next(p for p in status(c)["vision"]["ports"] if p["name"] == "port_A")
    assert abs(a["xyz_mm"][0] - 400) < 5 and abs(a["xyz_mm"][1] + 100) < 5, a
    assert a["z_source"] == "taught pose"


def test_vision_needs_the_driver(env):
    c, cell, _ = env
    r = c.post("/api/vision/teach", json={"client": "B", "name": "port_A", "u": 10, "v": 10})
    assert r.status_code == 403
