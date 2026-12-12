"""Controller lock: exactly one browser session (the Driver) may move the robot; all others view.

Sessions are identified by a client id the browser keeps in localStorage. The lock is released when the driver
releases it, when another session takes over (explicit, confirmed in the UI), or after `timeout_s` without a heartbeat.
The "person at e-stop?" confirmation is remembered per session (once per session, as required).
"""

from __future__ import annotations

import threading
import time


class ControllerLock:
    def __init__(self, timeout_s: float = 60.0):
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self.driver_id: str | None = None
        self.driver_name: str | None = None
        self._last_seen: dict[str, float] = {}
        self._names: dict[str, str] = {}
        self._estop_ack: set[str] = set()
        self.events: list[str] = []

    def seen(self, client_id: str, name: str | None = None) -> None:
        with self._lock:
            self._last_seen[client_id] = time.time()
            if name:
                self._names[client_id] = name
                if client_id == self.driver_id:
                    self.driver_name = name
            self._expire()

    def _expire(self) -> None:
        if self.driver_id and time.time() - self._last_seen.get(self.driver_id, 0) > self.timeout_s:
            self.events.append(f"{self.driver_name} timed out, control released")
            self.driver_id = self.driver_name = None

    def take(self, client_id: str, name: str, force: bool = False) -> tuple[bool, str]:
        with self._lock:
            self._expire()
            if self.driver_id and self.driver_id != client_id and not force:
                return False, f"{self.driver_name} is driving. Confirm to take over."
            previous = self.driver_name if self.driver_id and self.driver_id != client_id else None
            self.driver_id, self.driver_name = client_id, name
            self._names[client_id] = name
            self._last_seen[client_id] = time.time()
            return True, (f"Control taken over from {previous}." if previous else "You are the driver.")

    def release(self, client_id: str) -> bool:
        with self._lock:
            if self.driver_id == client_id:
                self.driver_id = self.driver_name = None
                return True
            return False

    def is_driver(self, client_id: str | None) -> bool:
        with self._lock:
            self._expire()
            return client_id is not None and client_id == self.driver_id

    def ack_estop(self, client_id: str) -> None:
        with self._lock:
            self._estop_ack.add(client_id)

    def has_ack(self, client_id: str) -> bool:
        return client_id in self._estop_ack

    def viewers(self) -> int:
        now = time.time()
        with self._lock:
            return sum(1 for cid, t in self._last_seen.items() if now - t < 10 and cid != self.driver_id)

    def info(self, client_id: str | None) -> dict:
        with self._lock:
            self._expire()
            return {
                "driver_name": self.driver_name,
                "you_are_driver": client_id is not None and client_id == self.driver_id,
                "estop_ack": client_id in self._estop_ack if client_id else False,
            }
