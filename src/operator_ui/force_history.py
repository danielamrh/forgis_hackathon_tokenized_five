"""Force history: 30 rows per second plus event rows (stops, limit changes, zeroing), live and as recordings.

- Live: the last 10 minutes (18 000 rows), always, in memory only (the UI polls rows newer than the last one it has).
- Recordings: saved only between Start and Stop, one CSV per recording in data/logs/force/rec_YYYYMMDD_HHMMSS.csv
  (gitignored). They can be listed, opened, downloaded and deleted. The action log keeps every stop anyway.
Columns: time (ms), push_pull_n (measured, + push / - pull), grip_n, contact_n (motor-current estimate), gripper_mm,
x_mm / y_mm / z_mm (tool position, base frame), action (what the arm was doing), event (empty for the timed rows).
"""

from __future__ import annotations

import csv
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

COLUMNS = ["time", "push_pull_n", "grip_n", "contact_n", "gripper_mm", "x_mm", "y_mm", "z_mm", "action", "event"]
RATE_HZ = 30
LIVE_ROWS = RATE_HZ * 600  # 10 min (events come on top)
PERIOD_S = 1.0 / RATE_HZ
REC_RE = re.compile(r"^rec_\d{8}_\d{6}$")


class ForceHistory:
    def __init__(self, folder: Path, sample):
        self.folder = Path(folder)
        self._sample = sample                 # () -> dict with the COLUMNS values (without time/event)
        self._lock = threading.Lock()
        self.rows: deque = deque(maxlen=LIVE_ROWS + 200)
        self.rec: dict | None = None          # {"id", "path", "t0", "rows"} while recording
        self._running = True
        threading.Thread(target=self._loop, name="force-history", daemon=True).start()

    def _loop(self) -> None:
        nxt = time.time()
        while self._running:
            try:
                self.add()
            except Exception:  # noqa: BLE001  (history is display only)
                pass
            nxt += PERIOD_S                       # fixed grid: no drift, 30 rows per second on average
            delay = nxt - time.time()
            if delay < -1.0:                      # fell far behind (laptop asleep): start again from now
                nxt, delay = time.time(), 0.0
            time.sleep(max(0.0, delay))

    def add(self, event: str = "") -> dict:
        now = time.time()
        d = self._sample() or {}
        row = {"t": round(now, 3), "time": datetime.fromtimestamp(now).strftime("%H:%M:%S.%f")[:-3],
               **{k: d.get(k) for k in COLUMNS if k not in ("time", "event")}, "event": event}
        with self._lock:
            self.rows.append(row)
            if self.rec:
                self._write(row)
                self.rec["rows"] += 1
        return row

    def event(self, text: str) -> dict:
        return self.add(event=text)

    def _write(self, row: dict) -> None:
        """Called with the lock held. The file stays open while recording (30 rows/s); flushed about once a second."""
        r = self.rec
        try:
            if r.get("f") is None:
                r["f"] = r["path"].open("a", newline="", encoding="utf-8")
                r["w"] = csv.writer(r["f"])
                r["w"].writerow(COLUMNS)
            r["w"].writerow([row.get(k) if row.get(k) is not None else "" for k in COLUMNS])
            if r["rows"] % RATE_HZ == 0:
                r["f"].flush()
        except OSError:
            pass

    @staticmethod
    def _close(r: dict) -> None:
        f = r.get("f")
        if f is not None:
            try:
                f.close()
            except OSError:
                pass

    # ----- recordings
    def start(self) -> dict:
        with self._lock:
            if self.rec:
                raise ValueError("Already recording.")
            now = time.time()
            rid = f"rec_{datetime.fromtimestamp(now):%Y%m%d_%H%M%S}"
            self.folder.mkdir(parents=True, exist_ok=True)
            path = self.folder / f"{rid}.csv"
            if path.exists():
                raise ValueError("Wait a second, then start again.")
            self.rec = {"id": rid, "path": path, "t0": now, "rows": 0}
        self.event("recording started")
        return self.rec_status()

    def stop(self) -> dict:
        if not self.rec:
            raise ValueError("Not recording.")
        self.event("recording stopped")
        with self._lock:
            done, self.rec = self.rec, None
            self._close(done)
        return {"id": done["id"], "rows": done["rows"], "seconds": round(time.time() - done["t0"])}

    def rec_status(self) -> dict | None:
        r = self.rec
        return None if not r else {"id": r["id"], "rows": r["rows"], "seconds": round(time.time() - r["t0"])}

    def path(self, rid: str) -> Path | None:
        if not REC_RE.match(rid or ""):
            return None
        p = self.folder / f"{rid}.csv"
        return p if p.exists() else None

    def recordings(self) -> list[dict]:
        out = []
        for p in sorted(self.folder.glob("rec_*.csv"), reverse=True):
            if not REC_RE.match(p.stem):
                continue
            try:
                with p.open(encoding="utf-8") as f:
                    n = max(0, sum(1 for _ in f) - 1)
            except OSError:
                n = 0
            out.append({"id": p.stem, "started": datetime.strptime(p.stem[4:], "%Y%m%d_%H%M%S").strftime("%d.%m. %H:%M:%S"),
                        "rows": n, "active": bool(self.rec and self.rec["id"] == p.stem)})
        return out

    def load(self, rid: str, limit: int = 200000) -> list[dict]:
        p = self.path(rid)
        if not p:
            return []
        if self.rec and self.rec["id"] == rid and self.rec.get("f"):
            with self._lock:
                self.rec["f"].flush()
        with p.open(newline="", encoding="utf-8") as f:
            return list(csv.DictReader(f))[-limit:]

    def delete(self, rid: str) -> bool:
        p = self.path(rid)
        if not p:
            return False
        if self.rec and self.rec["id"] == rid:
            raise ValueError("Stop the recording first.")
        p.unlink()
        return True

    # ----- live
    def since(self, t: float) -> list[dict]:
        with self._lock:
            return [r for r in self.rows if r["t"] > t]

    def shutdown(self) -> None:
        self._running = False
        with self._lock:
            if self.rec:
                self._close(self.rec)
