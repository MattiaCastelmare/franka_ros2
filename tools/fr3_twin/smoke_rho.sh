#!/bin/bash
# 9/12/2026: the KUKA-like pipeline in the realistic twin with the tracker's jitter calibrated on the 1/12 lab bag (GRASP_SIM_TRK_RHO
# 0.99: still palm raw 0.150 / 0.457 m/s p50 / p90 against the lab's 0.123 / 0.346; hand_state 0.101 / 0.237 against 0.086 / 0.206)
cd "$(dirname "$0")"
export RTF_MIN=0.30 GRASP_SIM_ZNEAR_M=0.02 GRASP_SIM_TRK_RHO=0.99
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true -p gq5_dir:=$M/gq5d2 -p tracker_min_hz:=27.0"
REAL="PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 OGGETTI=${OGG:-ball} GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json"
export FOLLOWER_ARGS="-p ik_orientation_weight:=0.3 -p null_limit_gain:=0.2 -p null_wrist_gain:=0.2 -p null_person_gain:=0.5 -p null_person_m:=0.25 -p null_iterations:=3 -p firmware_envelope_margin:=0.8"
N=${NTR:-2}
BRAIN_ARGS="-p confirm_look_deg:=60.0 -p confirm_above_m:=0.25" TRIALS=$N ./twin_run3.sh ${TAG:-fk_rho}_fr3 0 "$P" "" "$REAL"
BRAIN_ARGS="-p confirm_look_deg:=60.0" TRIALS=$N ./twin_run3.sh ${TAG:-fk_rho}_kcell 0 "$P" "" "CELLA=kuka $REAL"
touch ../../risultati/${TAG:-fk_rho}.done
