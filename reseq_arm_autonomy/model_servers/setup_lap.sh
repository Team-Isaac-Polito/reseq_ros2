#!/usr/bin/env bash
# One-time LAP-3B setup in the HPC home directory (it survives; scratch does not).
# Safe to re-run. Run it inside a GPU allocation: srun --jobid=<id> --overlap bash -l setup_lap.sh
set -euo pipefail

W="$HOME/arm_zero_shot"
L="$W/lap"
mkdir -p "$W"

# Keep every download and cache in the arm_zero_shot folder.
export UV_CACHE_DIR="$W/cache/uv"
export UV_PYTHON_INSTALL_DIR="$W/python"
export HF_HOME="$W/hf_cache"
export XDG_CACHE_HOME="$W/cache"
export OPENPI_DATA_HOME="$W/cache/openpi"
export GIT_LFS_SKIP_SMUDGE=1
# Home is on NFS and uv hardlinks do not work across it; copy instead.
export UV_LINK_MODE=copy
export PATH="$HOME/.local/bin:$PATH"

if ! command -v uv >/dev/null; then
  curl -LsSf https://astral.sh/uv/install.sh \
    | env UV_INSTALL_DIR="$HOME/.local/bin" UV_NO_MODIFY_PATH=1 sh
fi

if [ ! -d "$L/.git" ]; then
  git clone --recurse-submodules https://github.com/lihzha/lap.git "$L"
fi

cd "$L"
# The environment lives next to the code (uv default: .venv).
uv sync --group cuda
uv pip install -e .
# tensorflow 2.15 needs protobuf 4; a newer tensorflow-metadata fails to import with it.
uv pip install 'tensorflow-metadata==1.15.0'
# Same for numpy 1: a new pyarrow needs numpy 2.
uv pip install 'pyarrow<18'

# Weights, about 3B parameters.
if [ ! -d "$L/checkpoints/lap/params" ]; then
  uv run --no-sync hf download lihzha/LAP-3B --local-dir "$L/checkpoints/lap"
fi

# The LAP code wants the PaliGemma tokenizer from a gsutil bucket; gsutil is not installed,
# so fetch the same public file over https into the openpi cache.
T="$W/cache/openpi/big_vision"
mkdir -p "$T"
if [ ! -s "$T/paligemma_tokenizer.model" ]; then
  curl -sSL -o "$T/paligemma_tokenizer.model" \
    https://storage.googleapis.com/big_vision/paligemma_tokenizer.model
fi

uv run --no-sync python - <<'PY'
import jax
print('jax', jax.__version__, 'devices', jax.devices())
PY
echo "LAP-3B is installed in $L"
