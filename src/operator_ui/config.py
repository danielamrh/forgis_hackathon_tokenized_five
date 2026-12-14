"""Settings for the operator UI. Secrets come from env vars or the gitignored .env, never from code."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIMITS_FILE = REPO / "configs" / "limits.json"
LOG_DIR = REPO / "data" / "logs"
SNAP_DIR = REPO / "data" / "snapshots"


def poses_file(mock: bool) -> Path:
    # Separate file for mock: a pose taught on the fake cell must never reach the real arm.
    return REPO / "configs" / ("poses_mock.yaml" if mock else "poses.yaml")


def fingertip_file(mock: bool) -> Path:
    # pad-axis calibration for push/pull (fingertip.py); mock in its own file
    return REPO / "configs" / ("fingertip_mock.json" if mock else "fingertip.json")


def vision_dir(mock: bool) -> Path:
    # port templates + camera calibration of THIS cell (data/ is gitignored); mock in its own folder
    return REPO / "data" / ("vision_mock" if mock else "vision")


def tries_file(mock: bool) -> Path:
    return REPO / "data" / ("tries_mock.csv" if mock else "tries.csv")


def load_dotenv(path: Path = REPO / ".env") -> None:
    """KEY=VALUE lines from .env; real env vars win."""
    if not path.is_file():
        return
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))


def _flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


@dataclass
class Limits:
    """Safety limits. Defaults are deliberately low; the cell's own limits still apply on top."""

    max_joint_speed: float = 0.1      # rad/s, ceiling for every joint move
    max_lin_speed: float = 0.05       # m/s, ceiling for every Cartesian move (slider max)
    default_lin_speed: float = 0.02   # m/s, slider start value
    max_jog_mm: float = 10.0          # largest single jog step without confirmation
    max_jog_deg: float = 5.0
    z_min: float | None = None        # m, base frame. The cell has NO workspace box: this is our floor.
    stale_s: float = 0.5              # robot data older than this disables motion
    max_remote_mm: float = 100.0      # Remote tab: largest move to a dragged target, one "Go"
    max_remote_deg: float = 30.0      # Remote tab: largest orientation change, one "Go"
    # Contact force (N, above the free-air zero) that stops the arm, per step. START VALUES: tune on the robot.
    # "default" = jog and gripper, "transfer" also covers "go to pose". See force_guard.py.
    # MEASURED push / pull at the RG2-FT fingertips (N) that stops the arm during every UI motion (force_guard.py).
    # Editable on the push/pull bar. The motor-current limits above stay as the backup.
    push_stop_n: float = 15.0
    pull_stop_n: float = 40.0
    force_stop_n: dict = field(default_factory=lambda: {
        "default": 30.0, "grasp": 30.0, "extract": 40.0, "transfer": 40.0, "align": 30.0, "insert": 15.0,
        "verify": 40.0,
        # tap search (tap_search.py). "tap" and "push" are measured at standstill, "move" while moving (noisy)
        "insert tap": 15.0, "insert push": 40.0, "insert move": 60.0,
        # the same three, measured by the sensors in the fingertips: used instead of "tap" and "push" when they answer
        "fingertip tap": 5.0, "fingertip push": 35.0, "fingertip move": 45.0,
        # the way across (skills.py travel): the fingertips stop the arm, the estimate only when it is far off
        "carry": 150.0, "fingertip carry": 20.0, "fingertip extract": 40.0,
        # the trained model drives (model_pick.py): the estimate alone peaked at 65 N (A) and 105 N (B) in the recordings
        "model A": 80.0, "model B": 120.0})

    @classmethod
    def load(cls) -> "Limits":
        lim = cls()
        if LIMITS_FILE.is_file():
            for k, v in json.loads(LIMITS_FILE.read_text()).items():
                if k == "force_stop_n":
                    lim.force_stop_n.update(v)
                elif hasattr(lim, k):
                    setattr(lim, k, v)
        return lim

    def save(self) -> None:
        LIMITS_FILE.parent.mkdir(parents=True, exist_ok=True)
        LIMITS_FILE.write_text(json.dumps(self.__dict__, indent=2) + "\n")


@dataclass
class Settings:
    mock: bool = False
    read_only: bool = False   # monitor mode: watch the robot, never send a command (except STOP)
    fingertip: bool = True    # read the RG2-FT fingertip sensors from the cell's Foxglove bridge (read-only)
    foxglove_port: int = 8765
    address: str = ""
    token: str = ""
    cameras: list[str] = field(default_factory=lambda: ["cam1", "cam2"])
    camera_labels: dict[str, str] = field(default_factory=lambda: {"cam1": "Wrist (cam1)", "cam2": "Overhead (cam2)"})
    state_hz: float = 30.0       # robot state poll (force history rows come at this rate)
    camera_fps: float = 3.0
    limits: Limits = field(default_factory=Limits.load)

    @classmethod
    def from_env(cls) -> "Settings":
        load_dotenv()
        s = cls(
            mock=_flag("CELL_MOCK"),
            read_only=_flag("CELL_READONLY"),
            fingertip=os.environ.get("CELL_FINGERTIP", "1").strip().lower() not in ("0", "false", "no", "off"),
            address=os.environ.get("CELL_ADDRESS", ""),
            token=os.environ.get("CELL_TOKEN", ""),
        )
        cams = os.environ.get("CELL_CAMERAS")
        if cams:
            s.cameras = [c.strip() for c in cams.split(",") if c.strip()]
        return s
