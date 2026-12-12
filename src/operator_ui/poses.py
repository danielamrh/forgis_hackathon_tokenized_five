"""Taught poses, stored in configs/poses.yaml (real robot) or configs/poses_mock.yaml (mock).

Mock poses live in their own file on purpose: a pose taught on the fake cell must never be sent to the real arm.
"""

from __future__ import annotations

import math
import re
import threading
from datetime import datetime
from pathlib import Path

import yaml

STANDARD_NAMES = [
    "start_A", "start_B", "port_A", "port_B",
    "approach_start_A", "approach_start_B", "approach_port_A", "approach_port_B",
    "entry_A", "entry_B",  # plug tip ~2 mm inside the opening: switches the insert step to the tap search
    "home",
]
NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,40}$")


class PoseStore:
    def __init__(self, path: Path):
        self.path = path
        self._lock = threading.Lock()
        self.poses: dict[str, dict] = {}
        self.load()

    def load(self) -> None:
        if self.path.is_file():
            data = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
            self.poses = data.get("poses", {}) or {}

    def _save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        header = ("# Taught poses for cell C-06. joints in rad (J1..J6), tcp_pose [x, y, z, qx, qy, qz, qw] in m, base frame.\n"
                  "# Written by the operator UI (Teach tab). Re-teach after the board or a holder moves.\n")
        body = yaml.safe_dump({"poses": self.poses}, sort_keys=True, default_flow_style=None)
        self.path.write_text(header + body, encoding="utf-8")

    @staticmethod
    def valid_name(name: str) -> bool:
        return bool(NAME_RE.match(name or ""))

    def save(self, name: str, joints: list[float], tcp_pose: list[float], by: str) -> dict:
        if not self.valid_name(name):
            raise ValueError("Pose name: letters, digits, _ or -, max 40 characters.")
        if any(not isinstance(v, (int, float)) or math.isnan(v) for v in list(joints) + list(tcp_pose)):
            raise ValueError("Robot pose has missing values (NaN): cannot save.")
        entry = {
            "joints": [round(float(v), 6) for v in joints],
            "tcp_pose": [round(float(v), 6) for v in tcp_pose],
            "saved": datetime.now().isoformat(timespec="seconds"),
            "by": by,
        }
        with self._lock:
            self.poses[name] = entry
            self._save()
        return entry

    def delete(self, name: str) -> bool:
        with self._lock:
            if name in self.poses:
                del self.poses[name]
                self._save()
                return True
            return False

    def get(self, name: str) -> dict | None:
        return self.poses.get(name)

    def summary(self) -> list[dict]:
        out = []
        for name in sorted(self.poses, key=lambda n: (n not in STANDARD_NAMES, STANDARD_NAMES.index(n)
                                                       if n in STANDARD_NAMES else 0, n)):
            p = self.poses[name]
            t = p["tcp_pose"]
            out.append({"name": name, "tcp_mm": [round(v * 1000, 1) for v in t[:3]],
                        "saved": p.get("saved"), "by": p.get("by")})
        return out
