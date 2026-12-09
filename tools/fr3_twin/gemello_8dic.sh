#!/bin/bash
# 8/12/2026 10:15: the second FR3 twin queue (user's list of 8/12 09:50). Each run through twin_run.sh (HEAVY_BUSY / TWIN_RUNNING).
#   T3  T1 + arm_guard_mode 2 (slow / stop / back off the arm, links 3-8 vs the D455 skeleton, links 3-6 vs the object sphere)
#          + lock_obj_clear_m 0.03 (no lock whose IK puts links 3-6 on the object) + joint_envelope_margin 0.6 (every joint's speed
#          inside 60 % of the firmware envelope: joint 7 <= 3.2 rad/s)
#   T4  T3 + the node's temporal choice + relook with its clock fixed (relook_min_grasps 3)
#   then T1 and the best of T3 / T4 on seed 1 (44 offers each with seed 0)
cd "$(dirname "$0")"
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2"
FIX="-p offer_zone_m:=0.75 -p joint_limit_margin_rad:=0.15 -p arm_guard_m:=0.02"
NEW="-p arm_guard_mode:=2 -p arm_guard_slow_m:=0.06 -p lock_obj_clear_m:=0.03 -p joint_envelope_margin:=0.6"
TEMP="-p temporal:=true -p temporal_lockn:=3 -p temporal_lock:=0.9"
RL="-p relook_s:=1.0 -p relook_score:=0.7 -p relook_min_grasps:=3"
ENV="GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json GRASP_SIM_OFFER_AT_TAKE=1"
./twin_run.sh gq5d2_twin11_t3 0 "$P" "$FIX $NEW" "$ENV"
./twin_run.sh gq5d2_twin11_t4 0 "$P $TEMP" "$FIX $NEW $RL" "$ENV"
touch ../../risultati/gemello_8dic_a.done
