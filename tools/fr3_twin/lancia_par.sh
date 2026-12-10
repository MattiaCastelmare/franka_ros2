#!/bin/bash
# runs the given twin scripts side by side (each on its own ROS domain), the TWIN_RUNNING lock until all end
LOCK=/home/thales/Desktop/franka_ros2/.hand_tmp/h2r/out/TWIN_RUNNING
echo "parallel $(date +%T) $*" > "$LOCK"
for s in "$@"; do "$s" > "${s%.sh}.log" 2>&1 & sleep 20; done
wait
rm -f -- "$LOCK"
