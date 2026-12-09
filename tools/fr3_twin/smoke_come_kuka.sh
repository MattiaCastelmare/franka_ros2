#!/bin/bash
# 8/12/2026: smoke tests of the KUKA-like pipeline (PIPELINE=franka, the KUKA brain mirror with the KUKA observer) in the realistic
# twin, 1 object x 2 offers, only when line B leaves HEAVY_BUSY (twin_run2.sh):
#   fk_smoke     realism on (RTMW tracker, real mask, offer after HOME), the follower as it is
#   fk_smoke_ns  + the follower's null-space terms (limits, wrist, person) and the firmware envelope margin
cd "$(dirname "$0")"
export RTF_MIN=0.30   # 8/12: the KUKA-like pipeline (more nodes) runs at 0.33-0.34 on an unloaded PC
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2"
REAL="PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 OGGETTI=ball GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json"
./twin_run2.sh fk_smoke 0 "$P" "" "$REAL"
NS="-p null_limit_gain:=0.2 -p null_wrist_gain:=0.2 -p null_person_gain:=0.5 -p null_person_m:=0.25 -p null_iterations:=3 -p firmware_envelope_margin:=0.8"
FOLLOWER_ARGS="$NS" ./twin_run2.sh fk_smoke_ns 0 "$P" "" "$REAL"
touch ../../risultati/smoke_come_kuka.done
