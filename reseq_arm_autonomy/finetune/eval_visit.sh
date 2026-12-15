#!/usr/bin/env bash
# Evaluate a model server on one world variant, with the Gazebo window visible (VM).
# Usage: eval_visit.sh <variant number> <inspect trials> <touch trials> <seed> <server url> <label>
# EVAL_ARGS (environment) adds options to arm_eval, for example EVAL_ARGS=--touch-guard.
variant=$(printf 'v%02d' "$1")
inspect_trials="$2"
touch_trials="$3"
seed="$4"
url="$5"
label="$6"
python="$HOME/.venvs/reseq-arm/bin/python"
world="$HOME/arm_worlds/dexterity_$variant.world"
log="$HOME/logs/eval_${label}_$variant"

ulimit -c 0
source "$HOME/gzenv.sh"

kill_everything() {
  pkill -9 -f "/opt/ros/jazzy/|launch_params_|ros2_orin_ws/install|gz sim"
  sleep 3
}

kill_everything
nohup ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=true world:="$world" \
  manager_python:="$python" > "$log.sim.log" 2>&1 < /dev/null &
for _ in $(seq 1 60); do
  if "$python" -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
    break
  fi
  sleep 3
done
sleep 8
for task_trials in "inspect $inspect_trials" "touch $touch_trials"; do
  set -- $task_trials
  if [ "$2" -gt 0 ]; then
    "$python" -m reseq_arm_autonomy.evaluate --task "$1" --model smolvla --url "$url" \
      --trials "$2" --seed "$seed" --max-steps 60 $EVAL_ARGS --label="-$label-$variant" > "$log.$1.log" 2>&1
  fi
done
kill_everything
echo "eval $label $variant finished, sim processes left: $(pgrep -fc '/opt/ros/[j]azzy/|launch_param[s]_|ros2_orin_ws/instal[l]|gz si[m]')"
