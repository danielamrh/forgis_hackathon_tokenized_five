# CLAUDE.md – Forgis x NVIDIA hackathon, challenge C02 (cable insertion), cell C-06

## Task
Pull both cable ends (LC duplex, SC duplex) from the start holders and insert them into Port A (network card / SFP cage) and Port B (SC duplex adapter). Pass = fully seated, stays in when tugged. Judges score Demonstration, Run quality, Pipeline, UI ("easy to start, stop and monitor"), Creativity. Demo: Sunday 17:30.
Approach per step and evidence: `docs/C02_Cable_Insertion_Approach_Overview.pdf` (summary in README).

## Cell C-06 (tested 12 Dec 2026)
- UFactory 850 + OnRobot RG2-FT. Python client `cell-api` (cell runs 0.4.0; pip installs 0.5.0rc1, works).
- `Cell(CELL_ADDRESS, CELL_TOKEN)`; both from env vars or the gitignored `.env`. **Never put the address or token in git** (the repo is public). The private team pack lives in gitignored `team_share/`.
- Commands: move_j, move_l, move_c, stop, enable, recover, freedrive, servo, servo_pose (not in the client yet), jog. No calibrate.
- State 125 Hz, servo 100 Hz. `state()["mode"]`: "ready", "disabled", "freedrive", "protective_stop", e-stop text. Moves block; stop() works from another thread (one ZMQ socket per call, thread-safe).
- `state()["wrench"]` is NaN. Force estimate from motor currents: `state()["extras"]["estimated_tcp_wrench_0..5"]`.
- Cameras: cam1 = wrist (1280x720, rotated ~90°). cam2 = fixed overhead Basler ace USB3 (1920x1200, ~0.5 MB JPEG, slower to fetch), sees the whole board. There is no cam3 on this cell (the overview PDF's name was wrong).
- **No workspace box** on this cell: nothing stops the tool hitting the table except our own z floor (`configs/limits.json`, `z_min`).
- Foxglove: `ws://<cell>:8765`, layout in ForgisX/Hackathon-NvidiaxForgis-December `foxglove/cell_layout.json` (cams, 3D, robot_status, hand-eye calibration buttons). Its buttons bypass our UI's controller lock: developers only.
- No SpaceMouse/DualShock on the Jetson yet (jog_start refused).

## Task board (from photos, 12 Dec)
- End A = the whole **SFP module** (Delock 86199, SFP+ 10G 850 nm, bail latch) with the LC duplex plug in it →
  Port A = an SFP cage on a network card standing vertically on the board. Up to 40 N insertion (SFP MSA).
- End B = **SC duplex** plug (red/black boots, white duplex clip) → Port B = blue SC duplex adapter in a clamp
  on a rail, open at the top (vertical insertion).
- Both start holders are 3D-printed, **tilted**, on **rotatable round bases** that slide in rails. Approach poses
  must lie on the holder axis; re-teach (or use vision) when a holder is turned or moved.
- RG2-FT fingertips are round sensor pads; team prototype: printed caps with a deep pocket + push shoulder (SFP,
  Mode A) and a wide tip pocket (SC, Mode B).
- Calibration board on the table: **ChArUco 5 × 7, square 30 mm, marker 22 mm**. Black tape crosses mark positions.
- Exact holder angle, pad diameter and SFP cage direction: measure at the cell (not readable from the photos).

## Safety rules (always)
- Nothing moves the real robot unless a person is at the e-stop. Start slow: ≤ 0.1 rad/s, ≤ 0.05 m/s.
- Never raise speed limits above the cell's own. One driver at a time.

## Code layout
- `src/operator_ui/` – operator UI (FastAPI + WebSocket backend, plain HTML/JS frontend). Backend owns the ONLY Cell; all motion goes through `RobotService` (speed clamp, z floor, one motion at a time, stop() on error, every action logged to `data/logs/`).
  - `fake_cell.py` – mock Cell (CELL_MOCK=1 / `--mock`), with fault injection.
  - `force_guard.py` – stops UI motions when the contact force goes over the step's limit (`force_stop_n` in `configs/limits.json`). Manual moves never zero the force by themselves (small jogs would hide a growing pull). Not active for teleop, monitor mode or `run_policy.py`.
  - `lock.py` – controller lock (driver vs viewers, e-stop confirmation per session).
  - `poses.py` – taught poses → `configs/poses.yaml` (mock: `configs/poses_mock.yaml`, never used on the real arm).
  - `tries.py` – try log → `data/tries.csv` (mock: `tries_mock.csv`) + counters. Peak force is tared at try start (the force estimate has a ~5 N resting offset).
  - `skills.py` – skill runner: steps locate→grasp→extract→transfer→align→insert→verify per end (A, B), retries,
    recovery, live state for the UI. Step functions are BASELINES on taught poses; replace them (vision, tug test),
    keep the runner. Insert = guarded 1 mm steps along approach_port_X → port_X (any direction, also tilted),
    force cap `force_stop_n.insert` (15 N), spiral search perpendicular to that axis on jams (the spiral advances only after a jam, not
    after a protective stop). STOP cancels a run and is never retried.
  - `tap_search.py` – insert with a taught `entry_X` (plug tip ~2 mm inside the opening): taps at standstill on a
    spiral until the opening is found, then pushes, wiggles when stuck. Mock-tested; limits "insert tap/push/move".
  - `camera_stream.py` – the model's images, from the Foxglove bridge (15-20 images/s, already 640x480, same view as the
    recordings). `cell.image()` takes 3-10 s per image on C-06: never use it in a control loop.
  - `grip.py` – grip correction. `start_X` = the arm's pose with the gripper CLOSED on the plug in its holder. Teach
    `approach_start_X`, `approach_port_X`, `entry_X`, `port_X` with that same grip, WITHOUT opening in between. Every
    run compares its own grip with `start_X` and shifts those poses. Only valid while board and holders do not move.
  - `model_pick.py` + `configs/pickup.json` – pick-up by the trained GR00T model (Skills tab: Pick-up → Trained model).
    Drives until the model wants to close, then holds still, closes, checks the width. Two failed tries or no model
    → taught grip. Needs scripts/serve.sh + the SSH tunnel. Limits "model A" / "model B".
  - `fingertip.py` – MEASURED push (+) / pull (-) and grip force from the RG2-FT fingertip F/T sensors. cell-api
    does not pass them on; they are read (subscribe only) from the cell's Foxglove bridge ws://<cell>:8765, topics
    /gripper/left_wrench + /gripper/right_wrench (CDR WrenchStamped, ~20-33 Hz). Pad axis/sign for "pull" is found by
    "Calibrate direction" (pull the gripped cable by hand) -> configs/fingertip.json. Zeroed automatically at try
    start, before extract and at the insert approach. Peak push/pull per try in tries.csv. `CELL_FINGERTIP=0` turns it off.
    The arm's own `estimated_tcp_wrench` (motor currents) drifts several N at standstill: display / coarse guard only.
  - Cell → "3D twin" view (`static/remote.js`, the old Remote 3D tab): live 3D twin of the 850 (three.js + urdf-loader, vendored in
    `static/vendor/`, no internet needed) driven by the real joint angles; drag a target (move/rotate), the backend
    checks it (`/api/remote/check`: max 100 mm and 30° per Go, z floor) and moves only on Go (`/api/remote/go`,
    straight `move_l` through `_submit`: speed cap, force guard, STOP, read-only lock).
  - `static/robot/uf850.urdf`: our own URDF from UFACTORY's published 850 kinematics + C-06's 229 mm TCP; FK checked
    against the real robot: 2.5 mm / 0.2°. Meshes `static/robot/uf850/visual/` are UFACTORY's (BSD-3, LICENSE kept);
    NOT from Forgis' proprietary files. `kinematics.py` (FK + IK) is used by the mock only.
- `scripts/connect_check.py` – read-only connection check.
- `tests/` – `python -m pytest tests -q` (mock only, no robot).
- UX plan: `docs/ui/UX_PLAN.md`.

## Commands
- UI (mock): `python -m src.operator_ui --mock` → http://localhost:8000 (mock panel: "Seed demo poses + ports";
  `CELL_MOCK_TIME_SCALE=0.3` makes mock motions faster)
- UI (real robot, read-only monitor): `python -m src.operator_ui --monitor` (server refuses every command except STOP)
- UI (real robot, full control): `python -m src.operator_ui`
- Tests: `python -m pytest tests -q`
