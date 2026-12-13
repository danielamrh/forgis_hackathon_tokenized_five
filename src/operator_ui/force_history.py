"""Force history: one row per second plus event rows (stops, limit changes, zeroing), live and per day.

- Live: the last 10 minutes in memory (the UI polls rows newer than the last one it has).
- Past: every row is appended to data/logs/force_YYYYMMDD.csv (gitignored), one file per day.
Columns: time, push_pull_n (measured, + push / - pull), grip_n, contact_n (motor-current estimate), gripper_mm,
action (what the arm was doing), event (empty for the 1 s rows).
"""

from __future__ import annotations

import csv
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

COLUMNS = ["time", "push_pull_n", "grip_n", "contact_n", "gripper_mm", "action", "event"]
LIVE_ROWS = 600            # 10 min at 1 row/s (events come on top)
PERIOD_S = 1.0
DAY_RE = re.compile(r"^\d{8}$")


class ForceHistory:
    def __init__(self, folder: Path, sample):
        self.folder = Path(folder)
        self._sample = sample                 # () -> dict with the COLUMNS values (without time/event)
        self._lock = threading.Lock()
        self.rows: deque = deque(maxlen=LIVE_ROWS + 200)
        self._running = True
        threading.Thread(target=self._loop, name="force-history", daemon=True).start()

    def _loop(self) -> None:
        while self._running:
            try:
                self.add()
            except Exception:  # noqa: BLE001  (history is display only)
                pass
            time.sleep(PERIOD_S)

    def add(self, event: str = "") -> dict:
        now = time.time()
        d = self._sample() or {}
        row = {"t": round(now, 3), "time": datetime.fromtimestamp(now).strftime("%H:%M:%S"),
               **{k: d.get(k) for k in COLUMNS if k not in ("time", "event")}, "event": event}
        with self._lock:
            self.rows.append(row)
            self._write(row, now)
        return row

    def event(self, text: str) -> dict:
        return self.add(event=text)

    def _write(self, row: dict, now: float) -> None:
        path = self.folder / f"force_{datetime.fromtimestamp(now):%Y%m%d}.csv"
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            new = not path.exists()
            with path.open("a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(COLUMNS)
                w.writerow([row.get(k) if row.get(k) is not None else "" for k in COLUMNS])
        except OSError:
            pass

    # ----- reading
    def since(self, t: float) -> list[dict]:
        with self._lock:
            return [r for r in self.rows if r["t"] > t]

    def days(self) -> list[str]:
        return sorted((p.stem.split("_", 1)[1] for p in self.folder.glob("force_*.csv")
                       if DAY_RE.match(p.stem.split("_", 1)[1])), reverse=True)

    def day_path(self, day: str) -> Path | None:
        if not DAY_RE.match(day or ""):
            return None
        p = self.folder / f"force_{day}.csv"
        return p if p.exists() else None

    def day(self, day: str, limit: int = 5000) -> list[dict]:
        p = self.day_path(day)
        if not p:
            return []
        with p.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        return rows[-limit:]

    def shutdown(self) -> None:
        self._running = False
