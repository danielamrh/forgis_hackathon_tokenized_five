"""The cameras' live images from the cell's Foxglove bridge (subscribe only), for the trained model.

`cell.image()` took 3-10 s per image on cell C-06. The bridge streams the same cameras at 15-20 images per second,
already at the recordings' size (640 x 480) and with the same view.
"""

from __future__ import annotations

import json
import struct
import threading
import time


def jpeg_of(message: bytes) -> bytes | None:
    """The JPEG inside a binary bridge message that carries a sensor_msgs/CompressedImage."""
    start = message.find(b"\xff\xd8\xff")
    return message[start:] if start >= 0 else None


class CameraStream:
    FRESH_S = 0.4      # an older image is not shown to the model

    def __init__(self, host: str, cameras, port: int = 8765):
        self.url, self.topics = f"ws://{host}:{port}", {f"/cameras/{c}/image": c for c in cameras}
        self.error = "connecting"
        self._latest: dict[str, tuple[float, bytes]] = {}
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="camera-stream", daemon=True)
        self._thread.start()

    def _loop(self):
        from websockets.sync.client import connect
        while self._running:
            try:
                with connect(self.url, subprotocols=["foxglove.sdk.v1", "foxglove.websocket.v1"], open_timeout=3,
                             max_size=None, compression=None) as ws:
                    self._read(ws)
            except Exception as e:  # noqa: BLE001  (no link, bridge restarted, ...): retry
                self.error = f"no camera stream ({type(e).__name__})"
                time.sleep(0.5)

    def _read(self, ws):
        subs: dict[int, str] = {}
        while self._running:
            try:
                m = ws.recv(timeout=1.0)
            except TimeoutError:
                continue
            if isinstance(m, str):
                d = json.loads(m)
                for c in d.get("channels", []) if d.get("op") == "advertise" else []:
                    cam = self.topics.get(c["topic"])
                    if cam and cam not in subs.values():
                        subs[len(subs) + 1] = cam
                        ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": len(subs), "channelId": c["id"]}]}))
            elif len(m) > 13 and m[0] == 1:
                cam, jpg = subs.get(struct.unpack_from("<I", m, 1)[0]), jpeg_of(m)
                if cam and jpg:
                    self._latest[cam] = (time.monotonic(), jpg)
                    self.error = ""

    def jpeg(self, cam: str) -> bytes | None:
        """The camera's latest image, None when there is no fresh one."""
        at, jpg = self._latest.get(cam, (0.0, None))
        return jpg if jpg and time.monotonic() - at < self.FRESH_S else None

    def ready(self, timeout_s: float = 4.0) -> bool:
        """Waits until every camera streams."""
        end = time.monotonic() + timeout_s
        while not all(self.jpeg(c) for c in self.topics.values()):
            if time.monotonic() > end:
                return False
            time.sleep(0.02)
        return True

    def close(self):
        self._running = False
