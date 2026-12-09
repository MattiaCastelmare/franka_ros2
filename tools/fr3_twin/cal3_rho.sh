#!/bin/bash
# 9/12: + 5 x 5 patch depth per keypoint and the palm-region depth (as the lab tracker); rho 0 and 0.97
# 9/12: after the depth outlier rule and the palm-region depth of the lab tracker in the RTMW emulation
# 9/12/2026: calibration of the twin tracker's frame-to-frame correlation against the 1/12 lab bag (still palm, raw tracker: 0.12 m/s
# median, 0.35 p90): the same smoke as fk_zn_fr3_y with the bag recorded, GRASP_SIM_TRK_RHO 0 (independent, as the bench) and 0.93
cd "$(dirname "$0")"
export RTF_MIN=0.30 GRASP_SIM_ZNEAR_M=0.02 BAG=1
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2 -p tracker_min_hz:=27.0"
REAL="PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 OGGETTI=ball GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json"
export FOLLOWER_ARGS="-p ik_orientation_weight:=0.3 -p null_limit_gain:=0.2 -p null_wrist_gain:=0.2 -p null_person_gain:=0.5 -p null_person_m:=0.25 -p null_iterations:=3 -p firmware_envelope_margin:=0.8"
export BRAIN_ARGS="-p confirm_look_deg:=60.0 -p confirm_above_m:=0.25"
GRASP_SIM_TRK_RHO=0.0 ./twin_run2.sh fk_cal3_rho0 0 "$P" "" "$REAL"
GRASP_SIM_TRK_RHO=0.97 ./twin_run2.sh fk_cal3_rho97 0 "$P" "" "$REAL"
touch ../../risultati/cal3_rho.done
