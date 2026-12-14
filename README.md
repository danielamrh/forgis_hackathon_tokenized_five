# Cable Insertion with a UFactory 850

Team **Tokenized Five** at the Forgis x NVIDIA Physical AI Hackathon, Schlieren, 12–13 Dec 2026. Challenge C02, Cable Insertion.

The robot pulls two fibre-optic plugs out of their holders, carries each one to its port and searches for the opening by touch. A GR00T N1.7 policy, trained on our own recordings, can do the gripping.

![Operator UI with the simulated robot](docs/ui/operator_ui.png)

*Our operator UI during a mission, here with the simulated robot.*

**Hardware:** UFactory 850 arm, OnRobot RG2-FT gripper with force sensors in the fingertips, one wrist camera and one fixed overhead camera.

**Task:** cable end A is an SFP module that goes into a network card. End B is an SC duplex plug that goes into an adapter on a rail. A plug counts as inserted when it is fully seated and stays in when tugged.

## Results on the real robot

| Step | Cable A (SFP) | Cable B (SC) |
|---|---|---|
| Grip with the trained policy | worked, about 8 mm from the recorded point | worked after a few attempts |
| Grip at a taught pose and pull out | worked | worked, but the plug slipped a few mm in the gripper |
| Carry to the port | worked | worked |
| Find the opening by touch | not confirmed | worked once, plug 16 of 19 mm deep |
| Fully inserted and latched | not confirmed | not confirmed |

**What is missing:** the tug test never felt a latch, and the full run (A, then B) never finished in one go. The current version on `main` joins two branches. It passes all tests with the simulated robot, but has not run on the real one.

## How it works

| Step | What we built |
|---|---|
| Grip | Drive to a taught pose, or let the policy approach and decide where to close. The width of the closed gripper shows whether it holds the right part of the plug |
| Pull out | Straight line along the holder, in the direction measured in our recordings |
| Carry | Straight up, across, turn on the spot, straight down. The plug stays above everything on the board |
| Insert | Tap the port at points 0.6 mm apart, up to 2 mm around the taught position. Little force means the opening is found: push in, and wiggle if it gets stuck |
| Check | Pull back gently. A latched plug holds against it |
| Recover | Back off and retry, or stop and ask a person |

Two things protect the arm in every step: the fingertip sensors stop it at a limit set per step, and a coarse force estimate from the motors works as a backup. The policy only grips. Everything after that is normal code, because a straight pull and a search pattern are easier to check and repeat.

### Training the policy

1. **Record:** 84 demonstrations driven with a gamepad, 57 of the SFP plug and 27 of the SC plug, about 12 minutes in total.
2. **Convert:** `scripts/convert_episodes.py` turns the recordings into a LeRobot dataset with both cameras, the joint angles and the gripper.
3. **Train:** GR00T N1.7 (3B) for 4000 steps on one NVIDIA GPU rented through Brev.
4. **Run:** the model stays on the GPU machine. The laptop sends it camera images through an SSH tunnel and gets joint targets back, about 0.25 s per answer.

```bash
python scripts/convert_episodes.py data/episodes data/pickup   # laptop: recordings to dataset
bash scripts/brev_setup.sh                                     # GPU machine: install GR00T
STEPS=4000 bash scripts/train.sh data/pickup                   # GPU machine: train
bash scripts/serve.sh ~/checkpoints/pickup/checkpoint-4000     # GPU machine: serve the model
ssh -N -L 5555:127.0.0.1:5557 <the GPU machine>                # laptop: open the tunnel
```

The recordings and the trained model are not in this repository.

## What we learned

- **The motor force estimate misled us.** It jumped by 30 to 120 N in free air, depending on the arm's pose. The fingertip sensors had only about 0.3 N of noise, so they now decide when to stop.
- **A few millimetres in the grip decide the insertion.** If the plug sits differently in the gripper than when the port was taught, the port position is wrong. The code measures part of this and corrects for it, but it can't see a plug that slips.
- **Reaching the end position does not mean inserted.** Once the plug went down beside the port, and the arm reported success. That is why there is a tug test and a check whether the plug touched anything on the way.
- **Camera delay can stop a policy completely.** Single image requests took over 7 s. Reading the live stream and sending JPEGs brought this down to 0.02 s for the images.

## Try it without a robot

```bash
pip install -r requirements.txt
python -m src.operator_ui --mock                  # UI with a simulated robot: http://localhost:8000
python scripts/mission.py --end AB --all --mock   # the whole task in the terminal
python -m pytest tests -q                         # all tests, about 11 minutes
```

In the UI: *Take control*, *Enable*, then *Seed demo poses + ports* and start the mission in the *Skills* tab. Press *Cable stuck* during a run to see the force limit stop the arm.

## Running the real robot

Someone must stand at the emergency stop, always. Set `CELL_ADDRESS` and `CELL_TOKEN` as environment variables or in a `.env` file, and never commit them.

```bash
python -m src.operator_ui --monitor               # only watch, the only command is STOP
python -m src.operator_ui                         # full control
python scripts/mission.py --end A                 # cable A, asks before every step
python scripts/mission.py --end AB --all          # both cables, asks once
python scripts/mission.py --end A --model         # the trained policy grips
python scripts/line_up_port.py --end A --write    # after teaching port_A: puts the poses above it in line
```

- **Only one program may drive the arm.** Close the UI before starting a script.
- **STOP** is the red button or Space. In a script it is Space, and the terminal window must be active.
- **Teach the poses again after anything on the board moved.** `configs/poses.yaml` holds the poses of our cell on 13 Dec. How to teach them is in [the checklist](docs/REAL_ROBOT_CHECKLIST.md).
- **Built-in limits:** 50 mm/s, jog steps of at most 10 mm or 5°, an optional lowest height, and one motion at a time. The cell itself does not stop the arm from hitting the table.
- **Force limits** are in `configs/limits.json`. The push and pull limits in the UI apply to manual moves. The automatic steps have their own.
- **One driver:** the first browser tab that clicks *Take control* drives, all others only watch. STOP works for everyone.

## Repository

```
src/operator_ui/   UI, skills, force guard, insertion search, simulated robot
scripts/           mission, policy runner, training, teaching helpers
configs/           taught poses, force limits, model configuration
tests/             tests, all with the simulated robot
docs/              planning and checklists
```

- [Comparison of approaches (PDF)](docs/C02_Cable_Insertion_Approach_Overview.pdf): our planning on the first day, not what we built in the end
- [UI concept](docs/ui/UX_PLAN.md)
- [Third-party licences](THIRD_PARTY_NOTICES.md)
