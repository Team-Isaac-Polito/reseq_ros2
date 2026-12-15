#!/usr/bin/env bash
# Run one generation visit in the container on the GPU node (EGL rendering through --nv).
# Usage: visit_hpc.sh <slot> <variant number> <episodes per task> <seed> [expert|smolvla] [url]
# The launch files write a temp config folder inside the workspace. Sims that run side by
# side would overwrite each other, so every slot gets its own copy mounted over that folder.
slot="$1"
W="$HOME/arm_finetune"
target="$W/ws/install/reseq_description/share/reseq_description/config/temp"
template="$W/state/temp_template"
slot_temp="$W/state/temp_$slot"
mkdir -p "$W/state"
if [ ! -d "$template" ]; then
  cp -r "$target" "$template"
fi
rm -rf "$slot_temp"
cp -r "$template" "$slot_temp"
exec apptainer exec --nv --writable-tmpfs --bind "$slot_temp:$target" \
  "$W/containers/ros_gz_sandbox" \
  bash "$W/ws/src/reseq_arm_autonomy/finetune/container/visit_inside.sh" "$@"
