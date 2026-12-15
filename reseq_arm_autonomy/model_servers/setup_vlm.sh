#!/usr/bin/env bash
# One-time Qwen3-VL-8B-Instruct setup in the HPC home directory (vLLM environment
# and weights). Safe to re-run. Run it inside a GPU allocation:
#   srun --jobid=<id> --overlap bash -l setup_vlm.sh
set -euo pipefail

W="$HOME/arm_zero_shot"
mkdir -p "$W"
export UV_CACHE_DIR="$W/cache/uv"
export UV_PYTHON_INSTALL_DIR="$W/python"
export HF_HOME="$W/hf_cache"
export XDG_CACHE_HOME="$W/cache"
export UV_LINK_MODE=copy
export PATH="$HOME/.local/bin:$PATH"

if [ ! -x "$W/envs/vlm/bin/python" ]; then
  uv venv --python 3.11 "$W/envs/vlm"
fi
# vLLM 0.19.1 brings torch 2.10 for CUDA 12.8. Newer vLLM needs torch for CUDA 13,
# which the driver of the compute nodes (CUDA 12.8) cannot run. vLLM 0.19.1 does not
# work with transformers 5 (Qwen3-VL image tokens fail), so transformers is pinned.
uv pip install --python "$W/envs/vlm/bin/python" 'vllm==0.19.1' 'transformers==4.57.3' huggingface_hub

"$W/envs/vlm/bin/hf" download Qwen/Qwen3-VL-8B-Instruct --local-dir "$W/qwen3-vl-8b"
"$W/envs/vlm/bin/python" -c "import vllm, transformers; print('vllm', vllm.__version__, 'transformers', transformers.__version__)"
echo "Qwen3-VL-8B-Instruct is in $W/qwen3-vl-8b"
