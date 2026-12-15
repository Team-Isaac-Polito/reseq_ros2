#!/usr/bin/env bash
# Stop every sim, container and generation script of this user on this node (not the model server).
pkill -9 -f "run_all_hp[c]|visit_hp[c]|visit_insid[e]|apptaine[r]|gz si[m]|reseq_arm_autonom[y]|/opt/ros/jazz[y]"
sleep 2
echo "sim processes left: $(ps -u "$USER" -o cmd | grep -c '[g]z sim')"
