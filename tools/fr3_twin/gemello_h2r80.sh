#!/bin/bash
# 5/12/2026: FR3 full twin (ROS, 1 kHz, old pipeline sim.launch.py), the 11 bench objects x 2 trials, same seed:
#   h2r80_twin11   the 80 % configuration (gq5h8 + mm9 + hand-aware candidates + kp/vec evaluator inputs)
#   ref_twin11     the twin's reference (policy_mm6 + gq5n2, simula.py defaults)
cd "$(dirname "$0")"
M=/ros2_ws/src/franka_experiments/models/rl_grasp
TIMEOUT_S=3600 POSE_EXTRA="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5h8 -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true" \
  nice -n 5 python3 simula.py h2r80_twin11 2 0 > ../../risultati/h2r80_twin11.out 2>&1
TIMEOUT_S=3600 nice -n 5 python3 simula.py ref_twin11 2 0 > ../../risultati/ref_twin11.out 2>&1
touch ../../risultati/gemello_h2r80.done
