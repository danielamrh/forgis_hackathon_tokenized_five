"""Try log: every try (one full attempt at the task) -> one CSV row, plus live counters.

Columns: timestamp, label, step_reached, peak_force_n, retries, recoveries, duration_s, success, note, by.
Phase 2: tries are started/ended by hand in the Log tab (manual or teleop tries).
Phase 3: the skill runner calls the same methods.
"""

from __future__ import annotations

import csv
import threading
import time
from datetime import datetime
from pathlib import Path

COLUMNS = ["timestamp", "label", "step_reached", "peak_force_n", "retries", "recoveries",
           "duration_s", "success", "note", "by", "peak_push_n", "peak_pull_n"]
STEPS = ["locate", "grasp", "extract", "transfer", "align", "insert", "verify"]


class TryLog:
    def __init__(self, path: Path):
        self.path = path
        self._lock = threading.Lock()
        self.current: dict | None = None
        self.rows: list[dict] = []
        if path.is_file():
            with path.open(newline="", encoding="utf-8") as f:
                self.rows = list(csv.DictReader(f))

    # ----- one try
    def start(self, by: str, label: str = "manual") -> dict:
        with self._lock:
            if self.current:
                raise ValueError("A try is already running: end it first.")
            self.current = {"label": label[:60] or "manual", "by": by, "t0": time.time(), "step": "",
                            "peak": 0.0, "retries": 0, "recoveries": 0, "push": None, "pull": None}
            return dict(self.current)

    def step(self, name: str) -> None:
        with self._lock:
            if self.current:
                self.current["step"] = name

    def add_retry(self) -> None:
        with self._lock:
            if self.current:
                self.current["retries"] += 1

    def add_recovery(self) -> None:
        with self._lock:
            if self.current:
                self.current["recoveries"] += 1

    def track_force(self, force_xyz) -> None:
        """Peak contact force of the running try, relative to the force at try start (tare).

        The cell's force estimate has a steady offset (gravity, gripper weight: ~5 N on C-06), so the raw
        magnitude would report ~5 N with no contact at all.
        """
        if not force_xyz or any(v is None for v in force_xyz):
            return
        with self._lock:
            c = self.current
            if not c:
                return
            if c.get("f0") is None:
                c["f0"] = list(force_xyz)
                return
            mag = sum((a - b) ** 2 for a, b in zip(force_xyz, c["f0"])) ** 0.5
            if mag > c["peak"]:
                c["peak"] = mag

    def note_peak(self, contact_n: float) -> None:
        """A contact force measured directly by a skill (already relative): kept if larger.

        The 10 Hz state poll can miss short peaks; the insert step reports what it measured.
        """
        with self._lock:
            if self.current and contact_n > self.current["peak"]:
                self.current["peak"] = contact_n

    def note_push_pull(self, value_n: float) -> None:
        """Measured fingertip push (+) / pull (-): keeps the largest push and the strongest pull of the try."""
        with self._lock:
            c = self.current
            if not c:
                return
            if value_n > 0 and (c["push"] is None or value_n > c["push"]):
                c["push"] = value_n
            if value_n < 0 and (c["pull"] is None or value_n < c["pull"]):
                c["pull"] = value_n

    def end(self, success: bool, note: str = "") -> dict:
        with self._lock:
            if not self.current:
                raise ValueError("No try is running.")
            c = self.current
            row = {
                "timestamp": datetime.fromtimestamp(c["t0"]).isoformat(timespec="seconds"),
                "label": c["label"],
                "step_reached": c["step"],
                "peak_force_n": f"{c['peak']:.1f}",
                "retries": str(c["retries"]),
                "recoveries": str(c["recoveries"]),
                "duration_s": f"{time.time() - c['t0']:.1f}",
                "success": "1" if success else "0",
                "note": note[:200],
                "by": c["by"],
                "peak_push_n": "" if c.get("push") is None else f"{c['push']:.1f}",
                "peak_pull_n": "" if c.get("pull") is None else f"{c['pull']:.1f}",
            }
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._migrate_header()
            new = not self.path.exists()
            with self.path.open("a", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=COLUMNS)
                if new:
                    w.writeheader()
                w.writerow(row)
            self.rows.append(row)
            self.current = None
            return row

    def _migrate_header(self) -> None:
        """An older tries.csv without the new columns is rewritten once with the full header."""
        if not self.path.exists():
            return
        with self.path.open(newline="", encoding="utf-8") as f:
            header = next(csv.reader(f), [])
        if header == COLUMNS:
            return
        old = list(self.rows)
        with self.path.open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction="ignore")
            w.writeheader()
            for r in old:
                w.writerow({k: r.get(k, "") for k in COLUMNS})

    def cancel(self) -> None:
        with self._lock:
            self.current = None

    # ----- views
    def live(self) -> dict | None:
        c = self.current
        if not c:
            return None
        return {"label": c["label"], "step": c["step"], "elapsed_s": round(time.time() - c["t0"], 1),
                "peak_force_n": round(c["peak"], 1), "retries": c["retries"], "recoveries": c["recoveries"],
                "by": c["by"], "peak_push_n": None if c.get("push") is None else round(c["push"], 1),
                "peak_pull_n": None if c.get("pull") is None else round(c["pull"], 1)}

    def counters(self) -> dict:
        rows = self.rows
        ok = [r for r in rows if r.get("success") == "1"]
        cycle = [float(r["duration_s"]) for r in ok if r.get("duration_s")]
        return {
            "tries": len(rows),
            "successes": len(ok),
            "success_rate": round(100 * len(ok) / len(rows)) if rows else None,
            "recoveries": sum(int(r.get("recoveries") or 0) for r in rows),
            "retries": sum(int(r.get("retries") or 0) for r in rows),
            "mean_cycle_s": round(sum(cycle) / len(cycle), 1) if cycle else None,
        }

    def recent(self, n: int = 15) -> list[dict]:
        return list(reversed(self.rows[-n:]))
