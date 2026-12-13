"""Measured fingertip forces of the OnRobot RG2-FT: push / pull on the gripped part, and grip force.

Where the data comes from
- Each RG2-FT fingertip has a 6-axis force/torque sensor. The cell's rg2ft_node publishes them as ROS topics
  /gripper/left_wrench and /gripper/right_wrench (~33 Hz). cell-api does NOT pass them on, but the cell's
  Foxglove bridge (ws://<cell>:8765) does. This module SUBSCRIBES there, read-only: it never sends a command.
- In mock mode the values come from FakeCell (push from the simulated ports, pull from the stuck-cable fault).

What is shown
- grip_n: force normal to the pads (|Fz|, mean of both fingers): how hard the gripper squeezes.
- push_pull_n: the shear force along the insertion direction, summed over both fingers, relative to a zero
  taken with the part held but not loaded. Sign: + = PUSH (into a port), - = PULL (out of a holder, stuck cable).
- Which pad axis (x or y) and which sign mean "pull" is not documented: calibrate() finds it while someone pulls
  the gripped cable by hand. Until then x / + is assumed and the UI says "not calibrated".
"""

from __future__ import annotations

import asyncio
import json
import math
import struct
import threading
import time
from collections import deque
from pathlib import Path

TOPICS = {"/gripper/left_wrench": "left", "/gripper/right_wrench": "right"}
STALE_S = 1.0


def decode_wrench_cdr(payload: bytes) -> list[float]:
    """geometry_msgs/WrenchStamped in CDR (little endian) -> [fx, fy, fz, tx, ty, tz]."""
    b = payload[4:]                                   # 4-byte encapsulation header
    n = struct.unpack_from("<I", b, 8)[0]             # header.stamp (8 bytes), then frame_id length
    off = (12 + n + 7) & ~7                           # float64 alignment after the string
    return list(struct.unpack_from("<6d", b, off))


class FoxgloveSource:
    """Background reader of the two wrench topics from the cell's Foxglove bridge. Subscribe only."""

    def __init__(self, host: str, port: int = 8765, on_sample=None):
        self.url = f"ws://{host}:{port}"
        self.on_sample = on_sample
        self.error = "connecting"
        self._running = True
        threading.Thread(target=lambda: asyncio.run(self._run()), name="fingertip-ft", daemon=True).start()

    async def _run(self):
        import websockets  # installed with uvicorn[standard]
        while self._running:
            try:
                async with websockets.connect(self.url, subprotocols=["foxglove.sdk.v1", "foxglove.websocket.v1"],
                                              open_timeout=5, max_size=None) as ws:
                    subs: dict[int, str] = {}
                    self.error = "waiting for the wrench topics"
                    while self._running:
                        m = await asyncio.wait_for(ws.recv(), 10)
                        if isinstance(m, str):
                            d = json.loads(m)
                            if d.get("op") != "advertise":
                                continue
                            for c in d["channels"]:
                                side = TOPICS.get(c["topic"])
                                if side and side not in subs.values():
                                    sid = len(subs) + 1
                                    subs[sid] = side
                                    await ws.send(json.dumps({"op": "subscribe",
                                                              "subscriptions": [{"id": sid, "channelId": c["id"]}]}))
                        elif m and m[0] == 1 and len(m) > 13:     # binary message data
                            side = subs.get(struct.unpack_from("<I", m, 1)[0])
                            if side:
                                self.error = ""
                                self.on_sample(side, decode_wrench_cdr(m[13:]))
            except Exception as e:  # noqa: BLE001  (no link, bridge restarted, ...): retry
                self.error = f"no fingertip data ({type(e).__name__})"
                await asyncio.sleep(2.0)

    def stop(self):
        self._running = False


class MockSource:
    """Fingertip values from FakeCell, polled at ~30 Hz."""

    def __init__(self, cell, on_sample):
        self.cell, self.on_sample, self.error = cell, on_sample, ""
        self._running = True
        threading.Thread(target=self._loop, name="fingertip-mock", daemon=True).start()

    def _loop(self):
        while self._running:
            try:
                left, right = self.cell.fingertip_wrench()
                self.on_sample("left", left)
                self.on_sample("right", right)
                self.error = ""
            except Exception as e:  # noqa: BLE001
                self.error = f"no fingertip data ({type(e).__name__})"
            time.sleep(0.033)

    def stop(self):
        self._running = False


class FingertipFT:
    def __init__(self, calib_file: Path):
        self.calib_file = calib_file
        self._lock = threading.Lock()
        self.latest: dict[str, list[float] | None] = {"left": None, "right": None}
        self.t_rx = {"left": 0.0, "right": 0.0}
        self._count = deque(maxlen=200)
        self.zero: dict[str, list[float]] | None = None
        self.grip_zero: dict[str, float] | None = None   # pad Fz with the gripper OPEN and empty (sensor offset)
        self.calib = {"left": {"axis": 0, "sign": 1}, "right": {"axis": 0, "sign": 1}, "calibrated": False}
        if calib_file.is_file():
            try:
                self.calib.update(json.loads(calib_file.read_text()))
            except ValueError:
                pass
        self.source = None
        self.on_value = None   # callback(push_pull_n) for try tracking

    def attach(self, source) -> None:
        self.source = source

    # ----- input
    def on_sample(self, side: str, wrench: list[float]) -> None:
        if any(isinstance(v, float) and math.isnan(v) for v in wrench):
            return
        now = time.time()
        with self._lock:
            self.latest[side] = list(wrench)
            self.t_rx[side] = now
            self._count.append(now)
        if side == "right" and self.on_value:
            v = self.push_pull()
            if v is not None:
                self.on_value(v)

    # ----- derived values
    def available(self) -> bool:
        now = time.time()
        return all(self.latest[s] is not None and now - self.t_rx[s] < STALE_S for s in ("left", "right"))

    def _axial(self, side: str, w: list[float], zero: list[float] | None) -> float:
        c = self.calib[side]
        z = zero[c["axis"]] if zero else 0.0
        return c["sign"] * (w[c["axis"]] - z)

    def push_pull(self) -> float | None:
        """+ push, - pull, N, summed over both fingers, relative to the zero (if one was taken)."""
        with self._lock:
            if not all(self.latest.values()):
                return None
            z = self.zero or {}
            return sum(self._axial(s, self.latest[s], z.get(s)) for s in ("left", "right"))

    def shear(self) -> list[float] | None:
        """Raw x and y of both pads, N: [left x, left y, right x, right y]. None without fresh values. Compare two of
        them (tap_search.py): the change shows a push in ANY direction along the pads, without axis or sign."""
        now = time.time()
        with self._lock:
            if any(self.latest[s] is None or now - self.t_rx[s] > 0.5 for s in ("left", "right")):
                return None
            return [*self.latest["left"][:2], *self.latest["right"][:2]]

    def grip(self) -> float | None:
        """Squeeze force, N: |Fz| relative to the pads' value with the gripper open and empty (their offset)."""
        with self._lock:
            if not all(self.latest.values()):
                return None
            z = self.grip_zero or {"left": 0.0, "right": 0.0}
            return (abs(self.latest["left"][2] - z["left"]) + abs(self.latest["right"][2] - z["right"])) / 2

    def update_grip_zero(self, alpha: float = 0.2) -> None:
        """Call while the gripper is open and holds nothing: follows the pads' resting Fz (slow average), so an
        empty gripper reads ~0 N grip instead of the raw sensor offset."""
        with self._lock:
            if not all(self.latest.values()):
                return
            if self.grip_zero is None:
                self.grip_zero = {s: self.latest[s][2] for s in ("left", "right")}
            else:
                for s in ("left", "right"):
                    self.grip_zero[s] += alpha * (self.latest[s][2] - self.grip_zero[s])

    def tare(self) -> None:
        """Zero for push/pull: take it with the part held but not pushed or pulled."""
        with self._lock:
            if not all(self.latest.values()):
                raise ValueError("No fingertip data.")
            self.zero = {s: list(self.latest[s]) for s in ("left", "right")}

    def calibrate(self, seconds: float = 3.0, min_delta_n: float = 1.0) -> dict:
        """Someone PULLS the gripped cable by hand during `seconds`. Per finger, the pad axis (x or y) that changes
        most is the axial one; its sign is chosen so that this pull reads NEGATIVE. Sends nothing to the robot."""
        with self._lock:
            if not all(self.latest.values()):
                raise ValueError("No fingertip data.")
            base = {s: list(self.latest[s]) for s in ("left", "right")}
        peak = {s: [0.0, 0.0] for s in ("left", "right")}
        t_end = time.time() + seconds
        while time.time() < t_end:
            with self._lock:
                for s in ("left", "right"):
                    for ax in (0, 1):
                        d = self.latest[s][ax] - base[s][ax]
                        if abs(d) > abs(peak[s][ax]):
                            peak[s][ax] = d
            time.sleep(0.02)
        result = {}
        for s in ("left", "right"):
            ax = 0 if abs(peak[s][0]) >= abs(peak[s][1]) else 1
            d = peak[s][ax]
            if abs(d) < min_delta_n:
                raise ValueError(f"{s} finger changed only {abs(d):.1f} N: hold the cable firmly and pull harder.")
            result[s] = {"axis": ax, "sign": -1 if d > 0 else 1, "pull_delta_n": round(d, 2)}
        with self._lock:
            self.calib = {"left": {k: result["left"][k] for k in ("axis", "sign")},
                          "right": {k: result["right"][k] for k in ("axis", "sign")},
                          "calibrated": True, "when": time.strftime("%Y-%m-%d %H:%M")}
            self.zero = base
        self.calib_file.parent.mkdir(parents=True, exist_ok=True)
        self.calib_file.write_text(json.dumps(self.calib, indent=2) + "\n")
        return result

    def flip(self, reason: str = "") -> dict:
        """Invert push/pull on both fingers (same pad axis). For when a known push shows as pull, e.g. the plug pressed
        into the adapter reads negative. Saved like a calibration. Sends nothing to the robot."""
        with self._lock:
            for s in ("left", "right"):
                self.calib[s]["sign"] = -self.calib[s]["sign"]
            self.calib["calibrated"] = True
            self.calib["when"] = time.strftime("%Y-%m-%d %H:%M")
            self.calib["method"] = reason or "flipped by hand"
            calib = json.loads(json.dumps(self.calib))
        self.calib_file.parent.mkdir(parents=True, exist_ok=True)
        self.calib_file.write_text(json.dumps(calib, indent=2) + "\n")
        return calib

    def status(self) -> dict:
        avail = self.available()
        pp = self.push_pull() if avail else None
        rate = 0.0
        if len(self._count) > 2:
            span = self._count[-1] - self._count[0]
            rate = (len(self._count) - 1) / span / 2 if span > 0 else 0.0   # two topics -> per topic
        axes = "xy"
        return {
            "available": avail,
            "error": "" if avail else (getattr(self.source, "error", "") or "no fingertip data"),
            "push_pull_n": None if pp is None else round(pp, 2),
            "grip_n": None if not avail else round(self.grip(), 1),
            "rate_hz": round(rate, 0),
            "zeroed": self.zero is not None,
            "grip_zeroed": self.grip_zero is not None,
            "calibrated": bool(self.calib.get("calibrated")),
            "axes": {s: f"{'+' if self.calib[s]['sign'] > 0 else '-'}{axes[self.calib[s]['axis']]}"
                     for s in ("left", "right")},
        }

    def shutdown(self):
        if self.source:
            self.source.stop()
