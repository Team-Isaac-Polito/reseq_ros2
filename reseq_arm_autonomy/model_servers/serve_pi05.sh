#!/usr/bin/env bash
# Start the pi05_droid server in the background inside a GPU allocation.
# Usage: nohup srun --jobid=<id> --overlap bash -l serve_pi05.sh &  (from the login node)
# The port comes from the job id. The server listens on 127.0.0.1 only.
set -euo pipefail
: "${SLURM_JOB_ID:?Run this inside your GPU allocation}"

W="$HOME/arm_zero_shot"
# Two more than the LAP port: LAP, VLM and pi05 can share a node.
port="${PI05_PORT:-$((20002 + SLURM_JOB_ID % 10000))}"
run="$W/run/pi05-$SLURM_JOB_ID"
mkdir -p "$run"

export HF_HOME="$W/hf_cache"
export XDG_CACHE_HOME="$W/cache"
export OPENPI_DATA_HOME="$W/cache/openpi"
export UV_CACHE_DIR="$W/cache/uv"
export JAX_PLATFORMS=cuda
# Do not grab 75 percent of the GPU up front, so nvidia-smi shows the real need.
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export PATH="$HOME/.local/bin:$PATH"

cd "$W/lap"
nohup uv run --no-sync python "$W/model_servers/pi05_serve.py" --port "$port" \
  > "$run/serve.log" 2>&1 < /dev/null &
echo "$!" > "$run/pid"
echo "$port" > "$W/run/current-pi05-port"
echo "Starting pi05_droid pid $(cat "$run/pid"), log $run/serve.log"

for _ in $(seq 1 120); do
  if grep -q "pi05_droid ready" "$run/serve.log" 2>/dev/null; then
    echo "Ready on ws://127.0.0.1:$port"
    # Slurm kills the processes of a job step when the step ends, so this script stays
    # alive as long as the server runs. Start it with nohup from the login node.
    wait "$(cat "$run/pid")"
    exit 0
  fi
  if ! kill -0 "$(cat "$run/pid")" 2>/dev/null; then
    echo "The server stopped. Last log lines:"
    tail -n 40 "$run/serve.log"
    exit 1
  fi
  sleep 5
done
echo "Timed out waiting for the server; see $run/serve.log"
exit 1
