#!/usr/bin/env bash
# One visit inside the container: sim with one world variant, episodes per task, stop.
# TASKS (environment, default 'inspect touch') picks the tasks, e.g. TASKS=touch.
# Not run directly; use visit_hpc.sh. Several visits can run side by side (own slot each).
# Usage: visit_inside.sh <slot> <variant number> <episodes per task> <seed> <drive> <url>
slot="$1"
variant=$(printf 'v%02d' "$2")
episodes="$3"
seed="$4"
drive="${5:-expert}"
url="${6:-}"
W="$HOME/arm_finetune"
world="$W/worlds/dexterity_$variant.world"
log="$W/run/hpc_${slot}_${variant}_$seed"
batch="h${slot}_${variant}_$seed"

source /opt/ros/jazzy/setup.bash
source "$W/ws/install/setup.bash"
export ROS_DOMAIN_ID=$((40 + slot)) GZ_PARTITION="arm$slot"
export GZ_SIM_RESOURCE_PATH="$W/ws/src"
export RESEQ_ARM_URL="http://127.0.0.1:$((8800 + slot))"
export ROS_LOG_DIR="$W/run/roslog_$slot"
mkdir -p "$ROS_LOG_DIR"

setsid ros2 launch reseq_arm_autonomy gazebo.launch.py gui:=false headless_rendering:=true \
  world:="$world" api_port:=$((8800 + slot)) manager_python:=/usr/bin/python3 \
  > "$log.sim.log" 2>&1 < /dev/null &
sim_pid=$!

ready=0
for _ in $(seq 1 60); do
  if python3 -m reseq_arm_autonomy.client get_state 2> /dev/null | grep -q '"ready": true'; then
    ready=1
    break
  fi
  sleep 3
done

if [ "$ready" = 1 ]; then
  sleep 5
  for task in ${TASKS:-inspect touch}; do
    extra=""
    if [ "$drive" = smolvla ]; then
      extra="--drive smolvla --url $url --keep-failures"
    fi
    python3 -m reseq_arm_autonomy.generate --task "$task" --episodes "$episodes" \
      --attempts $((episodes * 2 + 4)) --seed "$seed" --batch "$batch" \
      --variant "dexterity_$variant" --buffer "$W/raw" $extra > "$log.$task.log" 2>&1
  done
  touch "$W/raw/$batch/COMPLETE"
else
  echo "slot $slot: the manager did not become ready" > "$log.failed"
fi

kill -INT -- "-$sim_pid" 2> /dev/null
sleep 8
kill -9 -- "-$sim_pid" 2> /dev/null
