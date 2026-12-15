#!/usr/bin/env bash
# One-time LeRobot + SmolVLA environment in the HPC home directory. Safe to re-run.
# Run it as a batch job on a CPU node (no GPU is needed to install):
#   sbatch -p <cpu-partition> -c 8 --mem 32G -t 02:00:00 setup_lerobot.sh   (or srun inside a GPU job)
# The compute nodes have a CUDA 12.8 driver, so torch comes from the cu128 wheel index.
set -euo pipefail

W="$HOME/arm_finetune"
mkdir -p "$W"/{raw,data,checkpoints,run,cache,python,scripts}
export UV_CACHE_DIR="$W/cache/uv"
export UV_PYTHON_INSTALL_DIR="$W/python"
export HF_HOME="$W/cache/hf"
export XDG_CACHE_HOME="$W/cache"
export UV_LINK_MODE=copy
export PATH="$HOME/.local/bin:$PATH"

if [ ! -x "$W/env/bin/python" ]; then
  uv venv --python 3.12 "$W/env"
fi
PY="$W/env/bin/python"
uv pip install --python "$PY" torch torchvision --index-url https://download.pytorch.org/whl/cu128
uv pip install --python "$PY" "lerobot[smolvla,training]" websockets msgpack pillow pytest
"$PY" -c "import torch, lerobot; print(torch, torch.__version__, torch.version.cuda, lerobot, lerobot.__version__)"
echo "LeRobot environment ready in $W/env"
