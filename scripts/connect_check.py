"""Read-only connection check for the robot cell (no motion).

Set the cell address and team token as environment variables first, so the
token never ends up in the code or in git:

    $env:CELL_ADDRESS = "<cell address>"
    $env:CELL_TOKEN   = "<team token>"

or put the same two lines as CELL_ADDRESS=... / CELL_TOKEN=... in a .env file
in the repo root (.env is gitignored).

Then run:

    python scripts/connect_check.py                     # capabilities + state + gripper
    python scripts/connect_check.py --cams cam1 cam2    # also save one image per camera
    python scripts/connect_check.py --watch-wrench 10   # print wrench/effort for 10 s
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

from cell_api import Cell, CellError


def load_dotenv(path):
    """Read KEY=VALUE lines from a gitignored .env file; real env vars win."""
    if not path.is_file():
        return
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))


def nan_summary(values):
    """Return 'all NaN', 'partly NaN' or 'measured' for a list of floats."""
    if not isinstance(values, (list, tuple)) or not values:
        return "missing"
    nans = sum(1 for v in values if isinstance(v, float) and math.isnan(v))
    if nans == len(values):
        return "all NaN (not measured)"
    if nans:
        return f"partly NaN ({nans}/{len(values)})"
    return "measured"


def fmt(values, digits=3):
    if not isinstance(values, (list, tuple)):
        return str(values)
    return "[" + ", ".join(f"{v:.{digits}f}" for v in values) + "]"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--cams", nargs="*", default=[], help="camera names from the organizers, e.g. cam1 cam3")
    parser.add_argument("--watch-wrench", type=float, default=0, metavar="SECONDS",
                        help="print wrench/effort repeatedly; press on the gripper by hand meanwhile")
    parser.add_argument("--out", default="data/connect_check", help="folder for state.json and images")
    args = parser.parse_args()

    load_dotenv(Path(__file__).resolve().parent.parent / ".env")
    address = os.environ.get("CELL_ADDRESS")
    token = os.environ.get("CELL_TOKEN")
    if not address or not token:
        sys.exit("Set CELL_ADDRESS and CELL_TOKEN first, as environment variables "
                 "or in a .env file in the repo root (see the top of this file).")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    print(f"Connecting to {address} ...")
    try:
        cell = Cell(address, token)
        caps = cell.capabilities()
    except CellError as e:
        sys.exit(f"Connection failed: {type(e).__name__}: {e}\n"
                 "Unreachable -> check Wi-Fi and address. NoAnswer -> cell busy or wrong port. "
                 "Auth error -> check the token.")

    print("\n=== Capabilities ===")
    print("robot:      ", caps.get("robot"))
    print("joints:     ", caps.get("joint_names"))
    print("commands:   ", caps.get("commands"))
    print("state rate: ", caps.get("state_rate_hz"), "Hz   servo rate:", caps.get("servo_rate_hz"), "Hz")

    st = cell.state()
    print("\n=== State ===")
    print("joints (rad):", fmt(st.get("position")))
    print("tcp pose:    ", fmt(st.get("tcp_pose"), 4), " [x y z (m), qx qy qz qw]")
    print("data age (s):", st.get("age_s"))
    for key in ("wrench", "effort"):
        print(f"{key:<12}:", nan_summary(st.get(key)), fmt(st.get(key)))
    print("all keys:    ", sorted(st.keys()))

    try:
        print("\n=== Gripper ===")
        print(cell.gripper_state())
    except CellError as e:
        print("gripper_state failed:", e)

    (out / "capabilities.json").write_text(json.dumps(caps, indent=2, default=str))
    (out / "state.json").write_text(json.dumps(st, indent=2, default=str))

    for cam in args.cams:
        try:
            jpg = cell.image(cam)
            path = out / f"{cam}.jpg"
            path.write_bytes(jpg)
            print(f"saved {path} ({len(jpg)} bytes)")
        except CellError as e:
            print(f"image('{cam}') failed:", e)

    if args.watch_wrench > 0:
        print(f"\n=== Watching wrench/effort for {args.watch_wrench:.0f} s: press on the gripper now ===")
        end = time.time() + args.watch_wrench
        while time.time() < end:
            s = cell.state()
            print(f"wrench {fmt(s.get('wrench'), 2)}   effort {fmt(s.get('effort'), 2)}   age {s.get('age_s')}")
            time.sleep(0.2)

    print(f"\nDone. Saved capabilities.json and state.json to {out}/")


if __name__ == "__main__":
    main()
