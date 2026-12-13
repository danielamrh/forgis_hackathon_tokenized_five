"""Port recognition from the fixed overhead camera (cam2), shown on the camera image and in the 3D twin.

How it works
- Teach once: the operator clicks a port in the overhead image. An 80 x 80 px patch around the click is kept as
  its template (data/vision/<name>.png). Every second, each template is searched in the newest frame
  (normalised cross-correlation, on a half-size image). Found = score >= MIN_SCORE; the box follows if the board moves.
- Calibrate once: the robot itself is the reference. Drive the tool to a point, click the tool tip in the overhead
  image, repeat >= 4 times spread over the board. The pairs (pixel, TCP x/y) give a homography image -> robot base
  plane. A found port's x/y comes from that; its height from the taught pose of the same name (port_A, ...),
  otherwise the mean height of the calibration points.

What it does NOT do
- It moves nothing and sends nothing to the robot. Positions are for display and for placing the Remote target;
  every move still goes through Go and its checks.
- The homography is exact on one plane only: parts that stand up from the board shift a little with perspective.
  Expect a few mm, enough to see and approach a port, not to insert (that stays force-controlled with the spiral).
"""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

PORTS = {"port_A": "Port A · SFP", "port_B": "Port B · SC", "start_A": "Start A", "start_B": "Start B"}
TPL_HALF = 40          # px around the click (full-size image): 80 x 80 template
SCALE = 0.5            # search on a half-size image: 4x faster, still sub-pixel enough for display
MIN_SCORE = 0.55       # below this a port counts as "not found" (covered by the arm, moved out of view, ...)
PERIOD_S = 1.0
MIN_POINTS = 4


class PortVision:
    def __init__(self, folder: Path, get_jpg, get_pose):
        self.folder = Path(folder)
        self._get_jpg, self._get_pose = get_jpg, get_pose
        self._lock = threading.RLock()
        self.templates: dict[str, dict] = {}      # name -> {"img": gray array, "size": [w, h] of the frame it came from}
        self.points: list[dict] = []               # calibration: {"px": [u, v], "xyz": [x, y, z] m}
        self.H = None
        self.rms_mm: float | None = None
        self.found: dict[str, dict] = {}           # name -> {"px": [u, v], "score": s, "t": time}
        self.size: list[int] | None = None         # [w, h] of the newest frame
        self.error = ""
        self._load()
        self._running = True
        threading.Thread(target=self._loop, name="port-vision", daemon=True).start()

    # ----- persistence
    def _load(self) -> None:
        import cv2
        meta = self.folder / "vision.json"
        if not meta.exists():
            return
        try:
            d = json.loads(meta.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        for name, t in (d.get("templates") or {}).items():
            img = cv2.imread(str(self.folder / f"{name}.png"), cv2.IMREAD_GRAYSCALE)
            if img is not None and name in PORTS:
                self.templates[name] = {"img": img, "size": t.get("size")}
        self.points = d.get("points") or []
        self._fit()

    def _save(self) -> None:
        self.folder.mkdir(parents=True, exist_ok=True)
        d = {"templates": {n: {"size": t["size"]} for n, t in self.templates.items()}, "points": self.points}
        (self.folder / "vision.json").write_text(json.dumps(d, indent=2), encoding="utf-8")

    # ----- frames
    def _frame(self):
        import cv2
        import numpy as np
        jpg = self._get_jpg()
        if not jpg:
            return None
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is not None:
            self.size = [int(img.shape[1]), int(img.shape[0])]
        return img

    def _loop(self) -> None:
        while self._running:
            try:
                if self.templates:
                    self.detect()
                else:
                    self._frame()          # keeps the frame size known: the UI maps clicks with it
                self.error = ""
            except Exception as e:  # noqa: BLE001  (vision is display only: never take the UI down)
                self.error = str(e)[:200]
            time.sleep(PERIOD_S)

    def detect(self, img=None) -> dict:
        import cv2
        img = self._frame() if img is None else img
        if img is None:
            return {}
        small = cv2.resize(img, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
        out = {}
        with self._lock:
            items = list(self.templates.items())
        for name, t in items:
            tpl = t["img"]
            if t.get("size") and t["size"][0] != img.shape[1]:   # the camera now sends another frame size
                k = img.shape[1] / t["size"][0]
                tpl = cv2.resize(tpl, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
            ts = cv2.resize(tpl, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
            if ts.shape[0] >= small.shape[0] or ts.shape[1] >= small.shape[1] or min(ts.shape) < 4:
                continue
            res = cv2.matchTemplate(small, ts, cv2.TM_CCOEFF_NORMED)
            _, score, _, loc = cv2.minMaxLoc(res)
            u = (loc[0] + ts.shape[1] / 2) / SCALE
            v = (loc[1] + ts.shape[0] / 2) / SCALE
            out[name] = {"px": [round(u, 1), round(v, 1)], "score": round(float(score), 3), "t": time.time()}
        with self._lock:
            self.found = out
        return out

    # ----- teaching
    def teach_port(self, name: str, u: float, v: float) -> dict:
        import cv2
        if name not in PORTS:
            raise ValueError(f"Unknown port {name}.")
        img = self._frame()
        if img is None:
            raise ValueError("No overhead camera image yet.")
        h, w = img.shape
        u, v = int(round(u)), int(round(v))
        if not (0 <= u < w and 0 <= v < h):
            raise ValueError("Click inside the camera image.")
        x0, y0 = max(0, u - TPL_HALF), max(0, v - TPL_HALF)
        x1, y1 = min(w, u + TPL_HALF), min(h, v + TPL_HALF)
        patch = img[y0:y1, x0:x1].copy()
        if patch.std() < 4:
            raise ValueError("That spot has almost no texture: click on the port itself (edges, slots, label).")
        with self._lock:
            self.templates[name] = {"img": patch, "size": [w, h]}
            self.folder.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(self.folder / f"{name}.png"), patch)
            self._save()
        self.detect(img)
        return self.found.get(name, {})

    def delete_port(self, name: str) -> bool:
        with self._lock:
            if self.templates.pop(name, None) is None:
                return False
            self.found.pop(name, None)
            p = self.folder / f"{name}.png"
            if p.exists():
                p.unlink()
            self._save()
            return True

    # ----- calibration (pixel -> robot base plane)
    def add_point(self, u: float, v: float, tcp_pose: list[float]) -> dict:
        if not tcp_pose or len(tcp_pose) < 3 or any(math.isnan(x) for x in tcp_pose[:3]):
            raise ValueError("No valid tool position from the robot.")
        if self.size and not (0 <= u < self.size[0] and 0 <= v < self.size[1]):
            raise ValueError("Click inside the camera image.")
        with self._lock:
            for p in self.points:
                if math.dist(p["xyz"][:2], tcp_pose[:2]) < 0.02:
                    raise ValueError("Move the tool at least 20 mm away from the other points first.")
            self.points.append({"px": [round(float(u), 1), round(float(v), 1)],
                                "xyz": [round(float(c), 5) for c in tcp_pose[:3]]})
            self._fit()
            self._save()
            return self.calib_status()

    def clear_points(self) -> None:
        with self._lock:
            self.points, self.H, self.rms_mm = [], None, None
            self._save()

    def _fit(self) -> None:
        import cv2
        import numpy as np
        self.H, self.rms_mm = None, None
        if len(self.points) < MIN_POINTS:
            return
        src = np.array([p["px"] for p in self.points], np.float64)
        dst = np.array([p["xyz"][:2] for p in self.points], np.float64)
        H, _ = cv2.findHomography(src, dst, 0)      # least squares over all points (no outlier rejection: few points)
        if H is None:
            return
        self.H = H
        err = [math.dist(self._map(H, p["px"]), p["xyz"][:2]) for p in self.points]
        self.rms_mm = round(1000 * math.sqrt(sum(e * e for e in err) / len(err)), 1)

    @staticmethod
    def _map(H, px) -> tuple[float, float]:
        x, y, w = H @ [px[0], px[1], 1.0]
        return (x / w, y / w)

    def to_base(self, u: float, v: float, name: str | None = None) -> tuple[list[float], str] | None:
        """Pixel -> [x, y, z] in the robot base frame (m), and where z came from."""
        with self._lock:
            if self.H is None:
                return None
            x, y = self._map(self.H, [u, v])
            pose = self._get_pose(name) if name else None
            if pose and pose.get("tcp_pose"):
                return [x, y, pose["tcp_pose"][2]], "taught pose"
            z = sum(p["xyz"][2] for p in self.points) / len(self.points)
            return [x, y, z], "calibration height"

    # ----- status
    def calib_status(self) -> dict:
        return {"n": len(self.points), "needed": MIN_POINTS, "ok": self.H is not None, "rms_mm": self.rms_mm,
                "points": [{"px": p["px"], "xyz_mm": [round(c * 1000, 1) for c in p["xyz"]]} for p in self.points]}

    def status(self) -> dict:
        with self._lock:
            found = dict(self.found)
            taught = set(self.templates)
        ports = []
        now = time.time()
        for name, label in PORTS.items():
            f = found.get(name)
            ok = bool(f and f["score"] >= MIN_SCORE and now - f["t"] < 5 * PERIOD_S + 2)
            entry = {"name": name, "label": label, "taught": name in taught, "found": ok,
                     "px": f["px"] if f else None, "score": f["score"] if f else None, "xyz_mm": None, "z_source": None}
            if ok:
                b = self.to_base(f["px"][0], f["px"][1], name)
                if b:
                    entry["xyz_mm"] = [round(c * 1000, 1) for c in b[0]]
                    entry["z_source"] = b[1]
            ports.append(entry)
        return {"camera": "cam2", "size": self.size, "ports": ports, "calib": self.calib_status(),
                "min_score": MIN_SCORE, "error": self.error}

    def shutdown(self) -> None:
        self._running = False
