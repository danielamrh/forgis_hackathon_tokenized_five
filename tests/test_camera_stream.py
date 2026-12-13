"""The live camera stream: latest image per camera, nothing stale."""

import json
import struct
import threading
import time

import pytest

pytest.importorskip("websockets")
from websockets.sync.server import serve  # noqa: E402

from src.operator_ui.camera_stream import CameraStream  # noqa: E402


def test_latest_image_per_camera_and_never_a_stale_one():
    streaming, done = threading.Event(), threading.Event()
    streaming.set()

    def bridge(ws):
        ws.send(json.dumps({"op": "serverInfo", "name": "test"}))
        ws.send(json.dumps({"op": "advertise", "channels": [
            {"id": 7, "topic": "/cameras/cam1/image"}, {"id": 8, "topic": "/robot/state"},
            {"id": 9, "topic": "/cameras/cam2/image"}]}))
        ids = {}
        for _ in range(2):
            for s in json.loads(ws.recv())["subscriptions"]:
                ids[s["channelId"]] = s["id"]
        assert set(ids) == {7, 9}
        n = 0
        while not done.is_set():
            if streaming.is_set():
                n += 1
                for channel in (7, 9):
                    ws.send(b"\x01" + struct.pack("<IQ", ids[channel], 0) + b"header" + b"\xff\xd8\xff" + f"{channel}:{n}".encode())
            time.sleep(0.02)

    with serve(bridge, "127.0.0.1", 45571, subprotocols=["foxglove.sdk.v1"]) as server:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        stream = CameraStream("127.0.0.1", ["cam2", "cam1"], 45571)
        assert stream.ready()
        first = stream.jpeg("cam1")
        assert first.startswith(b"\xff\xd8\xff7:") and stream.jpeg("cam2").startswith(b"\xff\xd8\xff9:")
        time.sleep(0.2)
        assert stream.jpeg("cam1") != first
        streaming.clear()
        time.sleep(0.6)
        assert stream.jpeg("cam1") is None            # old images are never shown to the model
        stream.close()
        done.set()
        server.shutdown()


def test_without_a_bridge_it_says_so():
    stream = CameraStream("127.0.0.1", ["cam1"], 45572)
    assert not stream.ready(0.5) and stream.jpeg("cam1") is None
    stream.close()
