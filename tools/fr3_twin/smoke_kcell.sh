#!/bin/bash
# 9/12: as smoke_come_kuka2.sh in the KUKA cell (CELLA=kuka): in the FR3 cell the offered object is at 0.50-0.60 m over the base, ABOVE the D405 at home (0.49 m): looking down it never sees it
# 8/12/2026 15:00: second smoke of the KUKA-like pipeline after fk_smoke / fk_smoke_ns (0/2: every CONFIRM ended 'false alarm: no
# object', the D405 looking straight down 30 cm beside the hand): the brain keeps the D405 on the palm in CONFIRM (confirm_look_deg),
# the follower weights the orientation more (ik_orientation_weight 0.3, was 0.1)
cd "$(dirname "$0")"
export RTF_MIN=0.30
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2"
REAL="CELLA=kuka PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 OGGETTI=ball GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json"
export BRAIN_ARGS="-p confirm_look_deg:=60.0"
export FOLLOWER_ARGS="-p ik_orientation_weight:=0.3 -p null_limit_gain:=0.2 -p null_wrist_gain:=0.2 -p null_person_gain:=0.5 -p null_person_m:=0.25 -p null_iterations:=3 -p firmware_envelope_margin:=0.8"
./twin_run2.sh fk_smoke_kcell 0 "$P" "" "$REAL"
touch ../../risultati/smoke_kcell.done
