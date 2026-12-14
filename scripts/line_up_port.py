"""Puts entry_B, approach_port_B and via_B exactly above the taught port_B, with the same rotation.

Teach only port_B (plug fully in, arm let go), close the operator UI (it would write its old poses back), then:
  python scripts/line_up_port.py            shows the poses
  python scripts/line_up_port.py --write    saves them, the old file stays as configs/poses_before.yaml
  python scripts/line_up_port.py --end A    the same for port A

  python scripts/line_up_port.py --deeper-grip-A 18    moves start_A this many mm further down along the plug

Both ports are plugged in straight from above. Moves nothing.
"""

import argparse
import math
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_policy import FIXED, fingertips  # noqa: E402

POSES = Path(__file__).resolve().parents[1] / "configs" / "poses.yaml"
# m above port_B: the plug tip 2 mm inside the opening, 15 mm above it, high enough to turn
ABOVE = {"entry_B": 0.019, "approach_port_B": 0.034, "via_B": 0.106}
ABOVE_A = {"entry_A": 0.016, "approach_port_A": 0.065, "via_A": 0.09}    # entry: as taught by hand on 13 Dec
DOWN_THE_PLUG_A = np.array([-0.20, -0.56, -0.81])    # along the plug in holder A, from port_A's grip and the model's way


def tool(q):
    t = np.eye(4)
    for fixed, angle in zip(FIXED, q):
        c, s = math.cos(angle), math.sin(angle)
        t = t @ fixed @ np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
    t[:3, 3] = fingertips(q)
    return t


def joints_for(goal, q):
    """The joints that bring the tool to this pose, from nearby ones."""
    q = np.array(q, float)

    def error(q):
        t = tool(q)
        r = goal[:3, :3] @ t[:3, :3].T
        return np.r_[goal[:3, 3] - t[:3, 3], 0.1 * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])]

    for _ in range(60):
        e = error(q)
        if np.linalg.norm(e) < 1e-8:
            return q
        slope = np.array([(error(q + 1e-6 * step) - e) / 1e-6 for step in np.eye(6)]).T
        q = q - np.linalg.lstsq(slope, e, rcond=None)[0]
    raise SystemExit("no joints found for this pose: nothing saved")


def lined_up(poses, end="B"):
    port = poses[f"port_{end}"]
    new = {}
    for name, up in (ABOVE if end == "B" else ABOVE_A).items():
        goal = tool(port["joints"])
        goal[2, 3] += up
        q = joints_for(goal, port["joints"])
        x, y, z, *turn = port["tcp_pose"]
        new[name] = {"by": "line_up_port", "joints": [round(float(v), 6) for v in q],
                     "saved": time.strftime("%Y-%m-%dT%H:%M:%S"), "tcp_pose": [x, y, round(z + up, 6), *turn]}
    return new


def deeper(poses, mm):
    grip = poses["start_A"]
    step = DOWN_THE_PLUG_A / np.linalg.norm(DOWN_THE_PLUG_A) * mm / 1000
    goal = tool(grip["joints"])
    goal[:3, 3] += step
    tcp = [round(float(v + d), 6) for v, d in zip(grip["tcp_pose"], step)] + grip["tcp_pose"][3:]
    return {"start_A": {"by": "line_up_port", "joints": [round(float(v), 6) for v in joints_for(goal, grip["joints"])],
                        "saved": time.strftime("%Y-%m-%dT%H:%M:%S"), "tcp_pose": tcp}}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--write", action="store_true", help="save them")
    parser.add_argument("--end", choices=["A", "B"], default="B")
    parser.add_argument("--deeper-grip-A", type=float, default=0.0, metavar="MM")
    args = parser.parse_args()
    text = POSES.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    if f"port_{args.end}" not in data["poses"]:
        raise SystemExit(f"port_{args.end} is not taught yet")
    if not -30 <= args.deeper_grip_A <= 30:
        raise SystemExit("at most 30 mm")
    new = deeper(data["poses"], args.deeper_grip_A) if args.deeper_grip_A else lined_up(data["poses"], args.end)
    for name, pose in new.items():
        print(f"{name:16} X {1000 * pose['tcp_pose'][0]:.1f}  Y {1000 * pose['tcp_pose'][1]:.1f}  Z {1000 * pose['tcp_pose'][2]:.1f} mm")
    if not args.write:
        print("nothing saved (add --write)")
        return
    shutil.copy(POSES, POSES.with_name("poses_before.yaml"))
    data["poses"].update(new)
    head = "".join(line for line in text.splitlines(True) if line.startswith("#"))
    POSES.write_text(head + yaml.safe_dump(data, sort_keys=True), encoding="utf-8")
    print("saved. Start the UI again to load them")


if __name__ == "__main__":
    main()
