"""Puts entry_B, approach_port_B and via_B exactly above the taught port_B, with the same rotation.

Teach only port_B (plug fully in, arm let go), close the operator UI (it would write its old poses back), then:
  python scripts/line_up_port.py            shows the poses
  python scripts/line_up_port.py --write    saves them, the old file stays as configs/poses_before.yaml

Only for port B: it is plugged in straight from above. Moves nothing.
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


def lined_up(poses):
    port = poses["port_B"]
    new = {}
    for name, up in ABOVE.items():
        goal = tool(port["joints"])
        goal[2, 3] += up
        q = joints_for(goal, port["joints"])
        x, y, z, *turn = port["tcp_pose"]
        new[name] = {"by": "line_up_port", "joints": [round(float(v), 6) for v in q],
                     "saved": time.strftime("%Y-%m-%dT%H:%M:%S"), "tcp_pose": [x, y, round(z + up, 6), *turn]}
    return new


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--write", action="store_true", help="save them")
    args = parser.parse_args()
    text = POSES.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    if "port_B" not in data["poses"]:
        raise SystemExit("port_B is not taught yet")
    new = lined_up(data["poses"])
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
