#!/usr/bin/env bash
# Serves a trained model to scripts/run_policy.py on the laptop.
#   bash scripts/serve.sh ~/checkpoints/uf850_cable/checkpoint-5000
# Only reachable from this machine: the laptop comes in through an SSH tunnel (see run_policy.py).
set -euo pipefail

MODEL="$(realpath "${1:?usage: bash scripts/serve.sh <checkpoint>}")"
export PATH="$HOME/.local/bin:$PATH"
cd "${GR00T:-$HOME/Isaac-GR00T}"
exec uv run python gr00t/eval/run_gr00t_server.py --model-path "$MODEL" --embodiment-tag NEW_EMBODIMENT \
  --host 127.0.0.1 --port 5555
