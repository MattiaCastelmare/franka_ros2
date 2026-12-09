#!/bin/bash
# 7/12/2026 (the user: "the twin like the real robot: real tracker and real masks"). The FR3 full twin with the real detector's
# measured errors on the D405 object mask (GRASP_SIM_REAL_MASK, grasp_sim.real_mask_2d: found 86 %, IoU p10 0.66 as measured
# on the user's 50 contours). The D405 hand skeleton is already the node's own MediaPipe + depth on the rendered images (hidden
# fingers land on the object, as on the robot). Same 11 objects x 2 offers, seed 0, after gemello_gq5d2.sh (perfect mask):
#   gq5d2_twin11_reale   gq5d2 + mm9 + hand-aware candidates
#   h2r80_twin11_reale   gq5h8 (the 5/12 configuration), to compare
cd "$(dirname "$0")"
until [ -f ../../risultati/gemello_gq5d2.done ]; do sleep 60; done
while [ "$(free -m | awk 'NR==2{print $7}')" -lt 4000 ]; do sleep 30; done
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true"
TIMEOUT_S=3600 POSE_EXTRA="$P -p gq5_dir:=$M/gq5d2" nice -n 5 python3 simula.py gq5d2_twin11_reale 2 0 > ../../risultati/gq5d2_twin11_reale.out 2>&1
while [ "$(free -m | awk 'NR==2{print $7}')" -lt 4000 ]; do sleep 30; done
TIMEOUT_S=3600 POSE_EXTRA="$P -p gq5_dir:=$M/gq5h8" nice -n 5 python3 simula.py h2r80_twin11_reale 2 0 > ../../risultati/h2r80_twin11_reale.out 2>&1
touch ../../risultati/gemello_reale.done
