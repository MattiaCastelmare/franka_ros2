#!/bin/bash
# 8/12/2026 10:20: T3 (16 -> 12 held, 4 drops, but hand contacts 16 -> 7, arm-object 23 -> 0, gripper on the hand 5 -> 1,
# reflexes 2 -> 1): the drops look like grasp choice variance (no guard or lock-check event in the dropped trials); 22 offers are
# too few. Seed 1 for T1 and T3, and the ablation: guard v2 alone (T3g) on both seeds, then T4 = T3 + the node's temporal
# choice + the relook with its clock fixed.
cd "$(dirname "$0")"
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2"
FIX="-p offer_zone_m:=0.75 -p joint_limit_margin_rad:=0.15 -p arm_guard_m:=0.02"
G2="-p arm_guard_mode:=2 -p arm_guard_slow_m:=0.06"
NEW="$G2 -p lock_obj_clear_m:=0.03 -p joint_envelope_margin:=0.6"
TEMP="-p temporal:=true -p temporal_lockn:=3 -p temporal_lock:=0.9"
RL="-p relook_s:=1.0 -p relook_score:=0.7 -p relook_min_grasps:=3"
ENV="GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json GRASP_SIM_OFFER_AT_TAKE=1"
./twin_run2.sh gq5d2_twin11_fix_s1 1 "$P" "$FIX" "$ENV"
./twin_run2.sh gq5d2_twin11_t3_s1 1 "$P" "$FIX $NEW" "$ENV"
./twin_run2.sh gq5d2_twin11_t3g 0 "$P" "$FIX $G2" "$ENV"
./twin_run2.sh gq5d2_twin11_t3g_s1 1 "$P" "$FIX $G2" "$ENV"
./twin_run2.sh gq5d2_twin11_t4 0 "$P $TEMP" "$FIX $NEW $RL" "$ENV"
touch ../../risultati/gemello_8dic_b.done
