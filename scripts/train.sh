#!/usr/bin/env bash
# Fine-tunes GR00T N1.7 on one dataset.
#   bash scripts/train.sh data/uf850_cable                     # 5000 steps, into ~/checkpoints/uf850_cable
#   STEPS=2000 BATCH=16 bash scripts/train.sh data/uf850_cable
# Out of GPU memory: a smaller BATCH. Run it in tmux, so it goes on when your connection drops.
set -euo pipefail

DATASET="$(realpath "${1:?usage: bash scripts/train.sh <dataset>}")"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
GR00T="${GR00T:-$HOME/Isaac-GR00T}"
CONFIG="$(realpath "${CONFIG:-$HERE/configs/uf850_config.py}")"
OUTPUT="$(realpath -m "${OUTPUT:-$HOME/checkpoints/$(basename "$DATASET")}")"
STEPS="${STEPS:-5000}"
export PATH="$HOME/.local/bin:$PATH"

# GR00T keeps old statistics when the data changes: make them anew
rm -f "$DATASET/meta/stats.json" "$DATASET/meta/relative_stats.json"

cd "$GR00T"
export NUM_GPUS=1 USE_WANDB=0 MAX_STEPS="$STEPS" SAVE_STEPS="${SAVE:-1000}" GLOBAL_BATCH_SIZE="${BATCH:-32}"
began=$SECONDS
uv run bash examples/finetune.sh \
  --base-model-path nvidia/GR00T-N1.7-3B \
  --dataset-path "$DATASET" \
  --modality-config-path "$CONFIG" \
  --embodiment-tag NEW_EMBODIMENT \
  --output-dir "$OUTPUT" \
  --save-only-model \
  -- --save_total_limit 2
echo "$STEPS steps in $(((SECONDS - began) / 60)) min: $OUTPUT/checkpoint-$STEPS"
