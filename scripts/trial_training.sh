#!/usr/bin/env bash
# Does the whole training work? 200 steps on a public dataset: an SO-101 arm plugging in an SFP cable.
# The result is no use on our robot. Downloads 3.2 GB, plus the base model.
#   bash scripts/trial_training.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
GR00T="${GR00T:-$HOME/Isaac-GR00T}"
ROOT="${ROOT:-$HOME/datasets}"
NAME=luw84/so101_sfp_insertion
export PATH="$HOME/.local/bin:$PATH" GIT_LFS_SKIP_SMUDGE=1

# GR00T reads LeRobot v2, the dataset is v3
if [ ! -f "$ROOT/$NAME/meta/episodes.jsonl" ]; then
  (cd "$GR00T" && uv run --project scripts/lerobot_conversion \
    python scripts/lerobot_conversion/convert_v3_to_v2.py --repo-id "$NAME" --root "$ROOT")
fi
# its first 6 values are the joints' positions; the close-up of the port takes the place of "front"
cat >"$ROOT/$NAME/meta/modality.json" <<'JSON'
{
    "state": {"single_arm": {"start": 0, "end": 5}, "gripper": {"start": 5, "end": 6}},
    "action": {"single_arm": {"start": 0, "end": 5}, "gripper": {"start": 5, "end": 6}},
    "video": {
        "front": {"original_key": "observation.images.side_nic"},
        "wrist": {"original_key": "observation.images.wrist"}
    },
    "annotation": {"human.task_description": {"original_key": "task_index"}}
}
JSON

export CONFIG="$GR00T/examples/SO100/so100_config.py" OUTPUT="${OUTPUT:-$HOME/checkpoints/trial}" STEPS="${STEPS:-200}" SAVE="${STEPS:-200}"
bash "$HERE/scripts/train.sh" "$ROOT/$NAME"

# loads the saved model and compares its predictions with the recording
cd "$GR00T"
uv run python gr00t/eval/open_loop_eval.py --dataset-path "$ROOT/$NAME" --embodiment-tag NEW_EMBODIMENT \
  --model-path "$OUTPUT/checkpoint-$STEPS" --traj-ids 0 --steps 200 --save-plot-path "$OUTPUT/trial.jpeg"
echo "The training works. Delete $OUTPUT when you need the space."
