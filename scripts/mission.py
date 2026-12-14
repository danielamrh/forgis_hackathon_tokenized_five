"""The UI's mission in the terminal, step by step: the same code, limits and poses, without the browser.

  python scripts/mission.py --end AB --all          the whole task in one go: cable A, then cable B. Asks once
  python scripts/mission.py --end A                 grip, pull out, carry, insert, let go: asks before every step
  python scripts/mission.py --end A --only PULL     one step: GO, PULL, CARRY, INSERT or RELEASE
  python scripts/mission.py --end A --mock          with the simulated arm

Needs CELL_ADDRESS and CELL_TOKEN as the UI does. Close the UI first: only one program may move the arm.
SPACE stops the arm and ends it. Someone at the emergency stop, always.
"""

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from src.operator_ui.orchestrator import SKILLS, TITLES  # noqa: E402


def space() -> bool:
    import msvcrt
    return bool(msvcrt.kbhit()) and msvcrt.getwch() == " "


def show(robot, seen: int) -> int:
    """Prints the new messages of the step."""
    events = robot.skills.events
    for e in events[seen:]:
        print(f"    {e['t']}  {e['text']}")
    return len(events)


def step(robot, title: str, plan: list, pressed=space) -> str:
    """Runs it. Returns "" or why it failed."""
    if robot.status()["mode"] != "ready":     # the cell switches the motors off after some stops
        robot.enable("terminal")
        time.sleep(1.5)
    robot.skills.events = []
    job, seen, said = robot.run_steps("terminal", title, plan), 0, False
    while not job["over"].wait(0.05):
        seen = show(robot, seen)
        if not said and pressed():
            said = True
            robot.stop("terminal")
    show(robot, seen)
    return job["error"]


def run(robot, ends: str, only: str, ask=input, pressed=space, through: bool = False) -> bool:
    """through: asks once, then only after a failure and before it lets go of a plug that did not latch."""
    missing = robot.mission.missing(list(ends))
    if missing:
        raise SystemExit("teach these poses first: " + ", ".join(missing))
    print(f"fingertip sensors: {'answer' if robot.fingertip.shear() else 'NO DATA'}")
    todo, go = [(end, kind) for end in ends for kind in ([only] if only else SKILLS)], False
    while todo:
        end, kind = todo[0]
        title = TITLES[kind].format(end)
        print(f"\n== {title}")
        if not go and ask("   path clear, cables loose, someone at the E-stop? type go: ").strip().lower() != "go":
            print("ended here, nothing more moves")
            return False
        go = through
        why = step(robot, title, [(end, skill) for skill in SKILLS[kind]], pressed)
        tcp = robot.cell.state()["tcp_pose"]
        print(f"   arm at X {1000 * tcp[0]:.1f}  Y {1000 * tcp[1]:.1f}  Z {1000 * tcp[2]:.1f} mm, "
              f"gripper {1000 * robot.cell.gripper_state()['width']:.1f} mm open")
        if robot.mission.stopped.is_set():
            print("   STOPPED")
            return False
        if why:
            print(f"   FAILED: {why}")
            if ask("   again? type r, anything else ends: ").strip().lower() == "r":
                continue
            return False
        if kind == "INSERT" and robot.skills.latched.get(end) is not True:
            print("   no latch felt: tug at the cable by hand before it lets go")
            go = False
        print("   done")
        todo.pop(0)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--end", required=True, choices=["A", "B", "AB"])
    parser.add_argument("--all", action="store_true", help="ask once, then run through")
    parser.add_argument("--only", choices=list(SKILLS), default="")
    parser.add_argument("--model", action="store_true", help="the trained model picks the plug up, not the taught grip")
    parser.add_argument("--mock", action="store_true", help="simulated arm")
    args = parser.parse_args()
    if args.mock:
        os.environ["CELL_MOCK"] = "1"
    import urllib.request
    try:
        urllib.request.urlopen("http://localhost:8000/api/status", timeout=1)
        if not args.mock:
            raise SystemExit("the UI is still running: close it with Ctrl+C first")
    except OSError:
        pass
    from src.operator_ui.config import Settings
    from src.operator_ui.robot import RobotService
    from src.operator_ui.server import make_cell

    settings = Settings.from_env()
    settings.cameras = []
    if not args.mock and not (settings.address and settings.token):
        raise SystemExit("set CELL_ADDRESS and CELL_TOKEN first")
    robot = RobotService(settings, make_cell(settings))
    for end in args.end:
        robot.pick_with_model[end] = args.model
    try:
        for _ in range(100):
            if robot.status()["connected"] and robot.fingertip.shear():
                break
            time.sleep(0.1)
        if not robot.status()["connected"]:
            raise SystemExit("no connection to the robot")
        print("SIMULATED arm" if args.mock else "REAL robot", "- SPACE stops it")
        if args.mock:
            from src.operator_ui.fake_cell import seed_demo
            seed_demo(robot.cell, robot.poses)
        run(robot, args.end, args.only, through=args.all)
    finally:
        robot.shutdown()


if __name__ == "__main__":
    main()
