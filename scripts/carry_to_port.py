"""Carries a gripped plug from its holder to straight above its port: up, across, turn, down. Stops there, never inserts.

  python scripts/carry_to_port.py --host <the cell> --end A            shows the way, moves nothing
  python scripts/carry_to_port.py --host <the cell> --end A --move     asks before each of the four moves

Needs port_A (or port_B) taught in the UI, the plug completely out of its holder, the UI closed, the cell's token in
CELL_TOKEN. SPACE stops the arm. It also stops when the fingertip sensors feel the cable pull or the plug touch
something (--max-touch). The motor estimate is no use here: it shifts by up to 100 N with the arm's pose.
Someone at the emergency stop, always.
"""

import argparse
import math
import os
from pathlib import Path

import numpy as np
import yaml

from line_up_port import joints_for, tool
from run_policy import Guard, Touch

POSES = Path(__file__).resolve().parents[1] / "configs" / "poses.yaml"
# m: height of the way across (over the network card and what is plugged into it), and where it stops above the plugged-in pose
WAY = {"A": {"across": 0.28, "above": 0.065}, "B": {"across": 0.22, "above": 0.034}}
TURN = "turn on the spot"
UP_SPEED, TURN_SPEED, MOTOR_N = 0.03, 0.1, 150.0  # m/s, rad/s, N


def plan(here, port, way):
    """The joints of the four stops: straight up, across without turning, turned on the spot, down to above the port."""
    def line(joints, x=None, y=None, z=None):
        """In small steps, as the arm goes: a solution found in one big step could be another arm posture."""
        begin = tool(joints)
        for f in np.linspace(0, 1, 16)[1:]:
            goal = begin.copy()
            for i, v in enumerate((x, y, z)):
                if v is not None:
                    goal[i, 3] = begin[i, 3] + f * (v - begin[i, 3])
            joints = joints_for(goal, joints)
        return joints

    x, y, height = tool(port)[:3, 3]
    across = max(way["across"], tool(here)[2, 3])
    up = line(here, z=across)
    return [("straight up", up), ("straight across, no turn", line(up, x=x, y=y)), (TURN, line(port, z=across)),
            ("straight down to above the port", line(port, z=height + way["above"]))]


def lowest(a, b):
    return min(tool(a + f * (b - a))[2, 3] for f in np.linspace(0, 1, 21))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", required=True)
    parser.add_argument("--end", required=True, choices=["A", "B"])
    parser.add_argument("--move", action="store_true", help="really go there")
    parser.add_argument("--max-touch", type=float, default=20.0, help="N at the fingertips, change since the start")
    args = parser.parse_args()
    token = os.environ.get("CELL_TOKEN")
    if not token:
        raise SystemExit("set CELL_TOKEN first")
    from cell_api import Cell

    run(Cell(args.host, token), lambda: Cell(args.host, token, timeout_s=1.0, connect_timeout_s=1.0), Touch(args.host), args)


def run(cell, guarded, touch, args):
    poses = yaml.safe_load(POSES.read_text(encoding="utf-8"))["poses"]
    if f"port_{args.end}" not in poses:
        raise SystemExit(f"port_{args.end} is not taught yet")
    port = np.array(poses[f"port_{args.end}"]["joints"], float)
    state = cell.state()
    here = np.array(state["position"], float)
    if math.dist(tool(here)[:3, 3], state["tcp_pose"][:3]) > 0.01:
        raise SystemExit("the arm model doesn't match the robot: nothing moved")
    stops = plan(here, port, WAY[args.end])
    caps, last = cell.capabilities(), here
    for name, q in stops:
        if (q < caps["joint_min"]).any() or (q > caps["joint_max"]).any():
            raise SystemExit(f"{name}: outside the joint limits")
        x, y, z = 1000 * tool(q)[:3, 3]
        print(f"{name:32} X {x:.0f}  Y {y:.0f}  Z {z:.0f} mm, joints turn up to {np.degrees(np.abs(q - last)).max():.0f} deg")
        last = q
    if lowest(stops[1][1], stops[2][1]) < tool(stops[2][1])[2, 3] - 0.04:
        raise SystemExit("the fingers would sink by more than 4 cm while turning: go closer by hand first")
    if not args.move:
        print("nothing moved (add --move)")
        return
    fingers = cell.gripper_state()
    if not 0.002 < fingers["width"] < 0.03:
        raise SystemExit(f"no plug in the gripper? It is {1000 * fingers['width']:.0f} mm open")
    if state["mode"] != "ready":
        raise SystemExit(f"the robot is not ready but {state['mode']}: enable it first")
    if not touch.zero():
        raise SystemExit("the fingertip sensors don't answer: nothing would stop the arm, not moving")
    for name, q in stops:
        if input(f"{name}: plug free, cable loose, someone at the E-stop? type go: ").strip().lower() != "go":
            raise SystemExit("stopped here")
        now = cell.state()
        extras = now.get("extras") or {}
        rest = np.array([extras.get(f"estimated_tcp_wrench_{i}", 0.0) for i in range(3)], float)
        guard = Guard(guarded(), rest, MOTOR_N, touch, args.max_touch)
        try:
            if name != TURN:
                way = tool(q)[:3, 3] - tool(now["position"])[:3, 3]
                pose = [float(p + d) for p, d in zip(now["tcp_pose"], way)] + list(now["tcp_pose"][3:])
                cell.move_l(pose, speed=UP_SPEED)
            else:
                cell.move_j([float(v) for v in q], speed=TURN_SPEED)
        except Exception as error:
            raise SystemExit(f"stopped: {guard.why or error}") from None
        finally:
            guard.done.set()
        print(f"  done, fingertips felt at most {guard.contact.most:.1f} N, motor estimate {guard.press.most:.0f} N")
        if guard.why:
            raise SystemExit(f"stopped: {guard.why}")
    x, y, z = (1000 * v for v in cell.state()["tcp_pose"][:3])
    print(f"above port {args.end}: X {x:.1f}  Y {y:.1f}  Z {z:.1f} mm. Go down by hand or in the UI, 1 mm at a time")


if __name__ == "__main__":
    main()
