"""The way from the laptop to the model: JPEGs through the relay, the model gets the same arrays as before."""

import subprocess
import sys
import threading
from pathlib import Path

import pytest

pytest.importorskip("msgpack_numpy")
import msgpack  # noqa: E402
import msgpack_numpy  # noqa: E402
import numpy as np  # noqa: E402
import zmq  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import run_policy  # noqa: E402

CONFIG = {"video": {"modality_keys": ["cam2", "cam1"]}, "state": {"modality_keys": ["arm", "gripper"]},
          "action": {"modality_keys": ["arm", "gripper"], "delta_indices": list(range(16))}}


def fake_gr00t(port, seen):
    socket = zmq.Context.instance().socket(zmq.REP)
    socket.bind(f"tcp://127.0.0.1:{port}")
    while True:
        request = msgpack.unpackb(socket.recv(), object_hook=msgpack_numpy.decode, raw=False)
        if request["endpoint"] == "get_modality_config":
            answer = CONFIG
        elif request["endpoint"] == "get_action":
            seen.append(request["data"]["observation"])
            answer = [{"arm": np.zeros((1, 16, 6)), "gripper": np.ones((1, 16, 1))}, {}]
        else:
            answer = {"error": f"Unknown endpoint: {request['endpoint']}"}
        socket.send(msgpack.packb(answer, default=msgpack_numpy.encode))


@pytest.mark.parametrize("relay", [True, False])
def test_the_model_sees_the_same_images(relay):
    model_port, relay_port = (45561, 45562) if relay else (45563, 45563)
    seen, process = [], None
    threading.Thread(target=fake_gr00t, args=(model_port, seen), daemon=True).start()
    if relay:
        process = subprocess.Popen([sys.executable, str(REPO / "scripts" / "jpeg_relay.py"), str(relay_port), str(model_port)])
    try:
        client = run_policy.Gr00t("127.0.0.1", relay_port, timeout_s=20)
        assert client.cameras() == ["cam2", "cam1"] and client.jpeg is relay
        red = np.zeros((480, 640, 3), np.uint8)
        red[..., 0], red[:, :320, 1] = 200, 90                      # RGB: a swapped colour order would show
        look = {"joints": [0.1] * 6, "width": 0.05, "images": {"cam2": red, "cam1": red[::-1].copy()}}
        for _ in range(3):
            arm, gripper = client(look, "pick up the SC connector")
        assert arm.shape == (16, 6) and gripper.tolist() == [1.0] * 16
        got = seen[-1]
        assert got["video"]["cam2"].shape == (1, 1, 480, 640, 3) and got["video"]["cam2"].dtype == np.uint8
        assert abs(got["video"]["cam2"][0, 0].astype(int) - red).mean() < 3
        assert got["state"]["arm"].shape == (1, 1, 6) and got["state"]["arm"].dtype == np.float32
        client.close()
    finally:
        if process:
            process.kill()
