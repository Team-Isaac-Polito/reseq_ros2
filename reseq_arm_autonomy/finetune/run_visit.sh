#!/usr/bin/env bash
# One visit of data generation on the VM: start the headless sim with one world variant,
# record expert episodes for both tasks, kill the sim.
# Usage: run_visit.sh <variant number> <episodes per task> <seed>

variant=$(printf 'v%02d' "$1")
episodes="$2"
seed="$3"
python="$HOME/.venvs/reseq-arm/bin/python"
world="$HOME/arm_worlds/dexterity_$variant.world"
log="$HOME/logs/visit_${variant}_$seed"

ulimit -c 0
source "$HOME/gzenv.sh"

kill_everything() {
  pkill -9 -f "/opt/ros/jazzy/|launch_params_|ros2_orin_ws/install|gz sim"
  sleep 3
}

wait_for_manager() {
  for _ in $(seq 1 60); do
    if "$python" -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
      return 0
    fi
    sleep 3
  done
  return 1
}

kill_everything
nohup ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=false world:="$world" \
  manager_python:="$python" > "$log.sim.log" 2>&1 < /dev/null &
if ! wait_for_manager; then
  echo "visit $variant $seed: the manager did not become ready"
  kill_everything
  exit 1
fi
sleep 5
for task in inspect touch; do
  "$python" -m reseq_arm_autonomy.generate --task "$task" --episodes "$episodes" \
    --attempts $((episodes * 2 + 4)) --seed "$seed" --batch "${variant}_$seed" \
    --variant "dexterity_$variant" > "$log.$task.log" 2>&1
done
kill_everything
touch "$HOME/arm_buffer/${variant}_$seed/COMPLETE"
echo "visit $variant $seed finished, sim processes left: $(pgrep -fc '/opt/ros/[j]azzy/|launch_param[s]_|ros2_orin_ws/instal[l]|gz si[m]')"
