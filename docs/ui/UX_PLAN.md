# C-06 Operator UI – UX plan (v1, for review)

**Goal:** one local web UI to start, stop and monitor cell C-06. Three users: *developer* (tests skills at the cell), *operator* (runs full tries), *PM* (10-min judge demo). UX first: every task ≤ 3 clicks, the state always visible, STOP always one key away.

## Architecture (fixed)
`browser(s) ⇄ WebSocket ⇄ FastAPI backend (owns the ONE Cell) ⇄ cell gateway <cell address>:5560`
- **Safe wrapper** around every motion: speed clamp (≤ 0.1 rad/s, ≤ 0.05 m/s default, never above the cell's), z-floor check (cell has *no* workspace box), timeout, `stop()` on any error, log line per action.
- **Command queue (1 worker):** moves block, so the backend runs one motion at a time; STOP bypasses the queue and calls `cell.stop()` directly.
- **State loop:** `state()` + `gripper_state()` at 10 Hz → pushed to all browsers. Cameras as JPEG at 3 fps.
- **Mock mode:** `CELL_MOCK=1` → `FakeCell` with the same methods (simulated pose, gripper, fake force, test images, injectable errors).
- **Controller lock:** first session that clicks "Take control" is *Driver*. Others are *Viewer*. Take-over = button + confirm; the old driver sees "Control taken by <name>". Lock drops after 60 s without heartbeat.

## Global layout (every screen)
```
┌ TOP BAR ─────────────────────────────────────────────────────────────────┐
│ ● READY  age 0.01 s · mode ready · enabled · DRIVER: Dai   [Take control]│
│ Now: idle            Next: —                                     [ STOP ]│
├ TABS: Cell | Teach | Skills | Record | Log | Demo ───────────────────────┤
```
STOP: big red, top-right, on every screen, **Space key** anywhere (also for viewers: STOP is never locked).

## Screens
| Screen | Content | Tasks |
|---|---|---|
| **Cell** (default) | status card · cam1 + cam2 · jog pad · gripper · speed slider · force plot | 1, 3, 4, 5 |
| **Teach** | freedrive toggle · "Save pose as ▾" · pose list with Go-to / Delete | 6 |
| **Skills** | one button per step + Full run · live state machine (step chips) · recovery list | 7 |
| **Record** | task text · Start / Stop + outcome · teleop on/off | 8 |
| **Log** | counters (tries, successes, recoveries, mean cycle) · tries table · action log | 9 |
| **Demo** | Start · STOP · current step (huge) · one camera · force trace · counters. Nothing else | 10 |

## States and what controls do
| State (from backend) | Light | Banner text | Motion controls |
|---|---|---|---|
| disconnected | ⚫ grey | "No connection to cell → check Wi-Fi, retrying…" | disabled |
| data stale (age_s > 0.5 s) | 🟠 amber | "Robot data is stale (x s)" | disabled |
| `mode=ready`, idle | 🟢 green | "Ready" | enabled (driver) |
| moving / skill running | 🔵 blue | "Moving: jog +X 5 mm" / "Skill: insert, step 3/5" | only STOP |
| `disabled` | 🟠 amber | "Motors off → press Enable" | Enable button only |
| `freedrive` | 🟠 amber | "Freedrive: move the arm by hand" | Save pose, Freedrive off |
| `protective_stop` / controller error | 🔴 red | "Protective stop → press Recover" | Recover wizard only |
| e-stop | 🔴 red | "E-STOP pressed → release it at the cell, then Recover" | Recover wizard only |
| viewer (any state) | – | "View only: Dai is driving. [Take control]" | all disabled except STOP |

Disabled buttons stay visible, greyed, with a one-line reason on hover/tap ("Robot is moving", "View only", "Stopped: recover first").

## Key flows (clicks counted from the Cell screen)
1. **Connect & status:** open `http://localhost:8000` → status visible at once (0 clicks). Driver: "Take control" (1).
2. **STOP → recover:** STOP/Space (1) → red banner + **Recover wizard**: ① "Cause removed? e-stop released?" [Recover] → `recover()` ② [Enable] → `enable(True)` ③ "Ready ✓" (3 clicks total).
3. **See:** cams are live on Cell (0). Snapshot (1) → saved to `data/snapshots/`.
4. **Feel:** force plot on Cell (0): `estimated_tcp_wrench` Fx/Fy/Fz, last 10 s, N; real `wrench` row shows "not available" while NaN. Gripper width (mm) + grip detected.
5. **Move safely:** step size [1|5|10 mm] · [1|5°] (1) → arrow/jog button (1). First motion per session: modal "Is a person at the e-stop?" [Yes, start]. Keys: ←→ X, ↑↓ Y, PgUp/PgDn Z, Q/E yaw. Gripper: Open / Close / width+force + Go.
6. **Teach:** Teach tab (1) → Freedrive on (2) → move by hand → "Save pose as start_A" (3) → `configs/poses.yaml`. Go-to: pose ▾ → "Go (slow)" → confirm "Move to port_A at 0.05 rad/s?".
7. **Run skills:** Skills tab (1) → "Insert" or "Full run" (2) → confirm (3). Step chips light up (locate → grasp → extract → transfer → align → insert → verify); recoveries listed live ("retry 2: spiral restart").
8. **Record:** Record tab (1) → Start (2) … Stop → [Success | Failure] (3).
9. **Log:** every try appends `data/tries.csv` (timestamp, step reached, peak force N, retries, duration s, success). Counters on Log + Demo.
10. **Demo:** Demo tab (1) → Start (2). Only STOP, step, cam, force, counters.

## Confirmations
None: small jogs (≤ 10 mm / 5°), gripper, snapshot, STOP. One confirm: go-to-pose, full run, skill step, take control, freedrive off, any move > 10 mm.

## Build order
- **Phase 1 (MVP, ~2 h):** backend + safe wrapper + FakeCell + lock + top bar/STOP/recover + Cell screen (status, cams, jog, gripper).
- **Phase 2:** force plot, Teach + poses.yaml, tries.csv + counters.
- **Phase 3:** Skills (state machine stub that calls our skill functions), Record/teleop, Demo mode.
Each phase: run in mock mode, list works/missing, commit on `feature/operator-ui`.

## Decisions to confirm
1. **Foxglove:** the cell already serves Foxglove at `ws://<cell address>:8765` with the organizers' layout (cam1/2/3, 3D arm, `robot_status`, effort plots, and a full **hand-eye calibration** button flow). It covers tasks 3/4 for developers in 0 min, but it can't do the lock, STOP-on-Space, jog, poses, counters or demo mode, and its buttons (freedrive, calibration moves) **bypass our lock**. Proposal: build our own UI for all 10 tasks; use Foxglove alongside, for developers only (debugging + calibration), never on the demo screen.
2. **Jog = small `move_l` steps** (blocking, safe), not `servo`. Holding a key repeats steps. Smooth enough for alignment; servo-based jog later if needed.
3. **z-floor:** refuse any target below a configured `z_min` (set once by touching the table) because the cell has no workspace box.
4. **Frontend:** plain HTML + vanilla JS + one small chart lib (uPlot, vendored). No build chain.
5. **No CLAUDE.md exists** in the repo yet; I used README + approach PDF + today's cell tests. I'll add a short CLAUDE.md with the cell facts in Phase 1.
