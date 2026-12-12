# First real-robot test – cell C-06 (checklist)

Goal: go from "UI tested in mock" to "full run on the real arm", one small step at a time.
Rule for every step: **if anything looks wrong → STOP (Space) first, think second.**
Tick the boxes, write down what you see in the right column or in the team chat.

## 0 · Before you start (5 min)

- [ ] **3 roles assigned:**
  - **Driver**: laptop, the only one who clicks *Take control*
  - **E-stop**: stands at the red e-stop button, hand on it, eyes on the arm, never at the laptop
  - **Observer**: watches the cable/board up close, writes down observations, says "STOP" out loud
- [ ] Driver says out loud before every new motion what will happen ("jog −Z 5 mm"). E-stop answers "ok".
- [ ] Nobody inside the arm's reach while it can move.
- [ ] Laptop on the event Wi-Fi, charger plugged in.
- [ ] Teammates' laptops: UI as **viewer only** (no *Take control*); announce in the chat: "Dai-Thang is driving".
- [ ] Staff asked: is it ok to move the arm now? Is the board where it will be for the demo?

## 1 · Start the UI on the real robot (2 min)

```powershell
cd C:\Users\daith\forgis_hackathon_tokenized_five; .venv\Scripts\python -m src.operator_ui
```

- [ ] Browser: http://localhost:8000. **No purple MOCK badge.** (If it is there → wrong mode, stop the server.)
- [ ] Top bar: data age **< 0.1 s**, mode shown (expected now: **freedrive**), light amber, not grey.
- [ ] **Take control** with your name, then nothing else yet.

## 2 · Read-only checks (no motion) (5 min)

| Check | Pass when | Note |
|---|---|---|
| [ ] Tool position plausible | X/Y/Z change when someone moves the arm by hand (freedrive) | |
| [ ] Wrist camera (cam1) | live image, updates ~3×/s | rotated ~90°: known |
| [ ] Fixed camera (cam3) | live image | known: not started → ask staff, not a blocker |
| [ ] Force plot | Fz moves by several N when E-stop person presses on the gripper | **this decides if force-guarded insert can work** |
| [ ] Force resting offset | write down Fx/Fy/Fz at rest (expected ≈ 0.7 / −2.2 / −4.7 N) | peak force is tared at try start |
| [ ] Gripper width | plausible mm value | |

If force does **not** react to pressing: stop here, tell the team. Insert must then use plan #2 (low grip + stall detection, see approach PDF step 6).

## 3 · Z floor (2 min) – the cell has NO workspace box

- [ ] Still in freedrive: E-stop person guides the gripper fingertips **lightly onto the table surface** next to the board.
- [ ] Teach tab is not needed: on the Cell tab click **Set floor = current Z** → confirm.
- [ ] Z floor shows a value (no orange "not set" warning anymore).
- [ ] Note: the floor stops Cartesian moves below that height, so later poses at the board must be **above** it. If the ports are lower than the table edge you touched, set the floor on the lowest surface the gripper may reach.

## 4 · Teach poses (15 min) – arm in freedrive, Teach tab

Teach in this order. For each: guide the arm by hand → choose the name → **Save pose** → read the X/Y/Z in the table.

| Pose | Where | Tip | Saved |
|---|---|---|---|
| `home` | safe pose high above the board | first, so you always have a way back | [ ] |
| `approach_start_A` | 30–50 mm back **along the tilted holder's axis** from the SFP module | gripper open, tilted like the holder, fingers aligned with the module | [ ] |
| `start_A` | fingertip caps around the **SFP module** (Mode A pocket, shoulder behind the module) | exactly where it should close; never grip the LC cable | [ ] |
| `approach_port_A` | ~15 mm in front of the **SFP cage**, on the cage's axis, module aligned | the insert moves along approach → port | [ ] |
| `port_A` | SFP module fully seated in the cage | the insert's end point | [ ] |
| `approach_start_B` / `start_B` | same for the SC duplex plug in its tilted holder (Mode B tip pocket, grip the housing body) | | [ ] |
| `approach_port_B` / `port_B` | ~15 mm **straight above** the blue SC adapter / plug seated | Port B is vertical | [ ] |

- [ ] **Each approach pose lies on the axis of its target** (the line approach → target is the pull or push direction). The start holders are **tilted** on rotatable bases, so their approach poses are tilted too; Port B is vertical; the SFP cage direction follows the card. Grasp, extract and insert all move in a straight line between the two poses.
- [ ] Write down the holder angle (from vertical) and the SFP cage direction: the team needs them for the vision step.
- [ ] End A is the **whole SFP module** (Delock 86199, with the LC plug in it), not only the LC plug. Insertion can need up to 40 N, the RG2-FT maximum: use the printed caps with the push shoulder, otherwise the module slips in the fingers.
- [ ] Freedrive **OFF** (Teach tab) while holding the arm. Status turns green **Ready** (if *Motors off* → **Enable motors**).

## 5 · First motion: jog (10 min) – Cell tab

Speed slider at **5 mm/s** for this whole section.

- [ ] First jog asks "Person at the e-stop?" → E-stop confirms out loud → **Yes**.
- [ ] **+Z 1 mm** → arm moves up 1 mm, Z readout +1.0. Then −Z 1 mm.
- [ ] ±X 1 mm, ±Y 1 mm: does the arm move in the direction you expected? Write down the real direction of +X and +Y (relative to the board).
- [ ] 5 mm steps in each direction.
- [ ] Rotation **+Rz 1°** and back. Tool rotates around itself, not swinging away.
- [ ] **STOP test:** speed 2 mm/s, jog 10 mm, press **Space** after ~1 s. Pass: arm stops at once, toast "Stopped by STOP.", status back to Ready.
- [ ] **Z floor test:** from close above the floor, jog −Z 10 mm → refused with "below the floor".

## 6 · Gripper (3 min)

- [ ] **Open** → fully open. **Close** (empty) → closes.
- [ ] **Force limit test:** nothing touches the gripper → **Zero force**. Set the *jog / gripper* limit to 15 N. Jog at 5 mm/s in free air: does it stay green? (If not, raise the limit: that is the noise.) Then the e-stop person holds a soft foam block in the way and you jog against it at 5 mm/s. Pass: arm stops, red message. Set the limit back.
- [ ] Width 20 mm, force 10 N → **Go** → stops at ~20 mm.
- [ ] With a plug held by hand between the fingers: width 5 mm, force 20 N → "holding something" shown.

## 7 · Go to pose (10 min) – Teach tab

- [ ] **Go to `home`**: read the preview (distance, largest joint change, time). If the joint change is > 45° → check the path is clear before confirming.
- [ ] Watch the path: a joint move does **not** go in a straight line. Is it clear of the board, cable and camera?
- [ ] Go to each `approach_*` pose (not the low poses yet). Arm arrives where it was taught?
- [ ] From `approach_start_A`, jog down slowly to check `start_A` is reachable without collision (the skill will do this with `move_l`).

## 8 · Skills, one step at a time (20 min) – Skills tab, end A

Watch the step chips and the events list. After each step: was it right? If not → STOP, write down why.

- [ ] **1. locate** → "using taught poses". Fails only if a pose is missing.
- [ ] **2. grasp** → goes to approach, opens, moves down, closes. Pass: "holding something", plug not rotated.
- [ ] **3. extract** → pulls in a straight line back to `approach_start_A` (along the holder axis). Pass: module out of the holder, holder not dragged or rotated on its base. If it sticks → STOP, write down.
- [ ] **4. transfer** → joint move to `approach_port_A`. Cable does not snag?
- [ ] **5. align** → stays at the approach pose (vision not connected yet).
- [ ] **6. insert** → moves 1 mm per step at 5 mm/s along approach → port (for the SFP cage this is not vertical). Watch the force plot.
  - Pass: reaches `port_A` depth, force stays < 15 N.
  - "force limit … N" → it backs off and tries the next spiral offset (up to 6 tries). Normal.
  - Write down the **peak force** of a good insert and of a jam → this tunes the 15 N limit.
  - Known risk: SFP insertion can need up to 40 N, more than the gripper can hold (RG2-FT max 40 N). If End A always jams → tell the team (fingertip design).
- [ ] **7. verify** → opens the gripper, retreats 20 mm. **Tug the cable by hand**: does it stay in? (The tug test is not automated yet.)
- [ ] Same steps for **end B** (SC). Note: never pull an SC plug by its housing (that releases it).

## 9 · Full run (10 min)

- [ ] **All steps, end A**, then **All steps, end B** (Skills tab).
- [ ] Then **▶ Demo** → **Start** → full run. E-stop person ready the whole time.
- [ ] At least **3 full runs**. Log tab: tries, successes, recoveries, mean cycle time.
- [ ] One run with a deliberate STOP in the middle → Recover → next run works.

## Abort immediately (STOP / e-stop) if

- the arm moves in an unexpected direction or faster than expected
- the cable is pulled tight or snags on something
- a holder or the board moves
- the force plot jumps above ~30 N
- the UI shows grey (no connection) or amber "stale" during a motion
- anyone enters the arm's reach

## Write down for the team

- [ ] Direction of +X / +Y relative to the board
- [ ] Force resting offset, peak force of a good insert, peak force of a jam
- [ ] Which steps worked, which failed and why (step + one sentence)
- [ ] Mean cycle time and success rate after the full runs (Log tab)
- [ ] Anything to ask staff (cam3, SpaceMouse, workspace box, SFP vs. LC for Port A)

Known limits of the current version: locate/align use taught poses only (no vision), verify does not tug automatically, extract has no latch handling, cam3 not started, no SpaceMouse on the cell yet. Holders on rotatable bases: re-teach the start poses whenever a holder is turned or moved.
