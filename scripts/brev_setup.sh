#!/usr/bin/env bash
# Installs GR00T N1.7 on a fresh GPU machine (Ubuntu, 40 GB+ of GPU memory). Safe to run again.
#   bash scripts/brev_setup.sh
set -euo pipefail

GR00T="${GR00T:-$HOME/Isaac-GR00T}"
COMMIT=83485ee431d67abd90f3d7032e917df368bef05f # the version our scripts were written for

nvidia-smi --query-gpu=name,memory.total --format=csv
df -h "$HOME" | tail -1

sudo apt-get update
sudo apt-get install -y ffmpeg git git-lfs curl
git lfs install
export PATH="$HOME/.local/bin:$PATH"
command -v uv >/dev/null || curl -LsSf https://astral.sh/uv/install.sh | sh

# neither the demo data nor the submodules (simulators) are needed
export GIT_LFS_SKIP_SMUDGE=1
[ -d "$GR00T/.git" ] || git clone https://github.com/NVIDIA/Isaac-GR00T "$GR00T"
cd "$GR00T"
git cat-file -e "$COMMIT^{commit}" 2>/dev/null || git fetch origin
git checkout --quiet "$COMMIT"
# uv reads this small file even on machines that never install it
git lfs pull --include "scripts/deployment/dgpu/wheels/*"
uv sync --python 3.12

uv run python -c "import torch; assert torch.cuda.is_available(), 'no GPU seen by torch'; print(torch.cuda.get_device_name())"
# the gated model GR00T is built on: without access nothing trains
uv run python - <<'PY'
from huggingface_hub import hf_hub_download

try:
    hf_hub_download("nvidia/Cosmos-Reason2-2B", "config.json")
except Exception as error:
    raise SystemExit(
        f"\nNO ACCESS to nvidia/Cosmos-Reason2-2B ({type(error).__name__}).\n"
        "1. Request it on https://huggingface.co/nvidia/Cosmos-Reason2-2B\n"
        "2. Log in here:  cd ~/Isaac-GR00T && uv run huggingface-cli login\n"
        "3. Run this script again"
    )
print("\nReady: access to Cosmos-Reason2-2B is fine.")
PY
