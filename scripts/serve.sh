#!/usr/bin/env bash
# Serves a trained model to scripts/run_policy.py on the laptop.
#   bash scripts/serve.sh ~/checkpoints/uf850_cable/checkpoint-5000
# The laptop's tunnel goes to port 5557 (jpeg_relay.py: small images), which asks the model on 5556.
# Not 5555: on Brev machines NVIDIA's GPU monitor uses it.
# Only reachable from this machine: the laptop comes in through an SSH tunnel (see run_policy.py).
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
MODEL="$(realpath "${1:?usage: bash scripts/serve.sh <checkpoint>}")"
export PATH="$HOME/.local/bin:$PATH"
cd "${GR00T:-$HOME/Isaac-GR00T}"
uv run python "$HERE/scripts/jpeg_relay.py" 5557 5556 &
trap 'kill %1 2>/dev/null' EXIT
uv run python gr00t/eval/run_gr00t_server.py --model-path "$MODEL" --embodiment-tag NEW_EMBODIMENT \
  --host 127.0.0.1 --port 5556
