"""Start the operator UI:  python -m src.operator_ui  [--mock] [--port 8000] [--lan]"""

from __future__ import annotations

import argparse
import os

import uvicorn


def main():
    p = argparse.ArgumentParser(description="C-06 operator UI")
    p.add_argument("--mock", action="store_true", help="fake robot (same as CELL_MOCK=1)")
    p.add_argument("--monitor", action="store_true",
                   help="read-only: watch the robot (state, cameras, force), send no commands except STOP")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--lan", action="store_true",
                   help="listen on all interfaces so teammates can open it (anyone on the Wi-Fi can then take control)")
    a = p.parse_args()
    if a.mock:
        os.environ["CELL_MOCK"] = "1"
    if a.monitor:
        os.environ["CELL_READONLY"] = "1"

    from .server import create_app
    app = create_app()
    host = "0.0.0.0" if a.lan else "127.0.0.1"
    mode = "MOCK (no robot)" if app.state.robot.s.mock else "REAL robot"
    if app.state.robot.s.read_only:
        mode += ", MONITOR (read-only: no commands except STOP)"
    print(f"\n  C-06 operator UI: http://localhost:{a.port}   [{mode}]")
    if a.lan:
        print("  --lan: reachable from other laptops on this network. Anyone there can take control.")
    print("  STOP: big red button or Space. Ctrl+C here quits the UI (and sends STOP if a move is running).\n")
    uvicorn.run(app, host=host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
