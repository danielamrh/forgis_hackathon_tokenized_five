# Forgis Hackathon: Cable Insertion

Forgis x NVIDIA Physical AI Hackathon, Schlieren, 12–13 Dec 2026. Challenge **C02 Cable Insertion**.

**Cell C-06:** UFactory 850 + OnRobot RG2-FT (beta), wrist camera (cam1) + fixed overhead camera (cam2).

**Task:** pull both cable ends (LC duplex end, SC duplex end) out of the start holders and insert them into **Port A** (network card / SFP cage) and **Port B** (SC duplex adapter on rail). Pass = fully seated and stays in when tugged.

## Approach overview

📄 **Full comparison (PDF):** [docs/C02_Cable_Insertion_Approach_Overview.pdf](docs/C02_Cable_Insertion_Approach_Overview.pdf)

The PDF compares 3–5 approaches per robot step (pros, cons, known challenges, evidence from studies). Approaches are ranked by expected judges' score within 32 h (Demonstration, Run quality, Pipeline, UI, Creativity). Values marked *[est.]* in the PDF are team estimates, not measurements.

### Recommended approach per step

| Step | What happens | Recommended approach |
|---|---|---|
| 0 | Calibrate cameras to the robot | ChArUco hand-eye calibration (`cell.calibrate` / OpenCV `calibrateHandEye`), recalibrate after any camera move |
| 1 | Locate board, holders and ports | ArUco markers + rail constraint (board = x, y, yaw; each holder = 1 position along its rail) |
| 2 | Grasp the cable end | Taught grasp relative to holder + custom printed fingertips (form-fit, push shoulder) + wrist-cam orientation check |
| 3 | Extract from start socket | Latch-aware scripted pull along the tilted holder axis, force-capped |
| 4 | Transfer between ports | End A first, then End B, on planned arc paths (`move_c`) |
| 5 | Align above the port | Pose from Step 1 → wrist-cam visual servoing, optionally a learned BC residual from SpaceMouse demos |
| 6 | Insert (critical step) | Force-guarded descent + spiral search + force cap + seat signature |
| 7 | Verify seated | Force signature (rise → drop at click → hard stop) + tug on boot/cable, plus camera check |
| 8 | Recovery | Explicit state machine: timeout → `stop()` → `recover()` → back off → re-locate → retry, retries shown on UI |

### NVIDIA pipeline

SpaceMouse demos via `record_start` (MCAP) → Cosmos Transfer augmentation on Brev → small BC residual → deployed inside the scripted safety envelope (or shadow mode). Isaac Sim uf850 twin for path checks.

### Biggest risk

SFP insertion force (up to 40 N) is at the RG2-FT grip limit (3–40 N). If End A includes the SFP module, a fingertip design that pushes on a shoulder is priority #1.

### Open questions for Forgis

1. Port A = SFP module into cage, or LC plug into an already seated module?
2. Which part is tugged during the pass check?
3. Is the wrench from the RG2-FT beta fingertips, and at what rate?
4. Are printed fingertips and fiducial stickers allowed?
5. What is randomized: holders on rails, the whole board, or both?
6. Is there a C02 baseline policy + dataset?

## Operator UI

Local web UI to start, stop and monitor the cell. Tabs: **Cell** (status, a viewport with Cameras / Wrist / Overhead / 3D twin, jog, gripper, force plot and history), **Teach** (freedrive, save poses, go to pose), **Skills** (run steps or a full run, live state machine with recoveries), **Record** (teleop + demo recording), **Log** (tries, counters).

```bash
pip install -r requirements.txt
python -m src.operator_ui --mock     # without the robot (fake cell)
python -m src.operator_ui --monitor  # real robot, read-only: watch state, cameras, force; no commands except STOP
python -m src.operator_ui            # real robot, full control: needs CELL_ADDRESS + CELL_TOKEN in env or .env
```

Open http://localhost:8000. **STOP = big red button or Space.** The first browser tab that clicks *Take control* is the driver; every other tab or laptop is view-only (STOP still works for everyone). `--lan` lets teammates open it from their laptops.

**Force limit:** while the UI moves the arm, it stops the arm when the contact force (estimate from motor currents, relative to a zero in free air) goes over the limit of the current step, for example when the cable is stuck. Green = OK, yellow = above 70 %, red = over the limit. Insert jams back off and retry; in other steps the arm backs off and a person must check. Limits are in `configs/limits.json` (`force_stop_n`) or on the Cell tab: **start values, tune them on the robot**. Teleop, `--monitor` and other programs are displayed but not stopped. To show it without the robot: `--mock`, *Seed demo poses + ports*, start a run, press *Cable stuck*.

**The whole task:** *Skills → Mission* in the UI, or without the browser (close the UI first, only one program may move the arm):

```bash
python scripts/mission.py --end AB --all --mock   # simulated arm
python scripts/mission.py --end AB --all          # real robot: cable A to port A, then cable B to port B
python scripts/mission.py --end A --model         # the trained policy grips instead of the taught pose (needs scripts/serve.sh running)
python scripts/line_up_port.py --end A --write    # after teaching port_A again: puts the poses above it straight (default: end B)
```

Status 13 Dec on the real arm: gripping, pulling and carrying worked for both ends. The insertion is not confirmed yet (the tug test felt no latch), and the full A + B run has not finished in one go. The poses in `configs/poses.yaml` are for cell C-06 as the board stood then: teach them again after anything moved.

The push / pull limits set in the UI stop manual moves. The skill steps have their own fingertip limits (`fingertip ...`, defaults in `src/operator_ui/config.py`).

Safety built in: speed capped at 50 mm/s, jog steps ≤ 10 mm / 5°, an optional Z floor (the cell has no workspace box), one motion at a time, "person at e-stop?" before the first motion, every action logged to `data/logs/`. UX plan: [docs/ui/UX_PLAN.md](docs/ui/UX_PLAN.md). Tests: `python -m pytest tests -q`.

## Repository structure

```
configs/   configuration files
data/      recordings and datasets
docs/      documentation (approach overview PDF)
scripts/   helper scripts
src/       source code
tests/     tests
```
