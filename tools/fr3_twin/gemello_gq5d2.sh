#!/bin/bash
# 7/12/2026: the FR3 full twin (ROS, 1 kHz, old pipeline sim.launch.py, as gemello_h2r80.sh of 5/12) with the evaluator gq5d2:
# the 11 bench objects x 2 trials, seed 0 = the same offers as h2r80_twin11 (gq5h8: 11/22) and ref_twin11 (gq5n2: 10/22).
# Waits for 4 GB of free RAM (the bench queues run beside it).
cd "$(dirname "$0")"
while [ "$(free -m | awk 'NR==2{print $7}')" -lt 4000 ]; do sleep 30; done
M=/ros2_ws/src/franka_experiments/models/rl_grasp
TIMEOUT_S=3600 POSE_EXTRA="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5d2 -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true" \
  nice -n 5 python3 simula.py gq5d2_twin11 2 0 > ../../risultati/gq5d2_twin11.out 2>&1
touch ../../risultati/gemello_gq5d2.done
