#!/bin/bash
# The FR3 twin with the final grasp configuration (config/grasp_fr3_finale.sh, the same as the real robot's):
# 22 hand-overs (11 objects x 2) with the real tracker / mask / hands-mask error models, lockstep (same seed = same run).
#   tools/fr3_twin/gemello.sh LABEL [SEED=0] [ROS_DOMAIN=89] [CPUS=0-15]
# Results: risultati/LABEL.{log,json,jsonl}, joints_LABEL.npz, video/LABEL.mp4; analysis: tools/fr3_twin/analisi/
# One twin at a time on a 13 GB PC (two twins + desktop work fill the RAM); two in parallel need different ROS domains.
cd "$(dirname "$0")"
[ -f ../../scripts/pc_local.sh ] && . ../../scripts/pc_local.sh   # this PC's container (not in git)
LABEL=${1:?usage: gemello.sh LABEL [SEED] [ROS_DOMAIN] [CPUS]}
export DOMINIO=${3:-89} FR3_CPUS=${4:-0-15}
export VIEWER=false GIUNTI=${GIUNTI:-1} TIMEOUT_S=${TIMEOUT_S:-3000} DISPLAY=$DISPLAY \
  OGGETTI=${OGGETTI:-mouse,ball,screwdriver,pen,cup,hammer,watch,cube,box,can,bottle} FOLLOWER_ARGS="-p rate:=200.0 $FOLLOWER_PLUS" \
  GRASP_SIM_LOCKSTEP=1 GRASP_SIM_TICK_MS=5 GRASP_SIM_PROFILE=1 GRASP_SIM_GRIP_DEBUG=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_TRK_RHO=0.93 GRASP_SIM_ZNEAR_M=0.02 \
  GRASP_SIM_REAL_MASK=${REAL_MASK-/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json} \
  GRASP_SIM_MODE_FOR=${GRASP_SIM_MODE_FOR:-watch:onfingers,bottle:onfingers} \
  GRASP_SIM_GIVE_TIMEOUT_S=15 GRASP_SIM_FORCE_HOME_S=1 GRASP_SIM_VIDEO=/ros2_ws/src/risultati/video/$LABEL.mp4
source ../../franka_thales_experiments/config/grasp_fr3_finale.sh || exit 1
# Experimental settings are isolated from the lab launcher. Keep the final overrides for A/B runs.
case "${FR3_PROFILE:-lab}" in
  lab) ;;
  presa_8cm|presa_75mm|seconda_vista)
    # Similar nominal approach speed to 10 cm in 1.45 s. Do not shorten the lift dwell.
    BRAIN_ARGS="$BRAIN_ARGS -p hand_grip_s:=3.5 -p pregrasp_m:=0.08 -p hand_descend_time_s:=1.18 \
      -p hand_close_timeout_s:=0.6 -p grasp_switch_n:=10 -p grasp_switch_hold_s:=0.3 \
      -p grasp_commit_abs_pad_s:=0.8 -p grasp_pad_track_min_n:=5 -p grasp_pad_track_s:=0.7"
    POSE_ARGS="$POSE_ARGS -p rules_margin_w:=0.5 -p rules_hand_prefer_m:=0.012"
    ;;
  *) echo "Unknown FR3_PROFILE. Choose lab, presa_8cm, presa_75mm or seconda_vista." >&2; exit 2 ;;
esac
if [[ $FR3_PROFILE == presa_75mm || $FR3_PROFILE == seconda_vista ]]; then
    # FR3keep245. Include contacts during withdrawal, even on failed trials.
    export GRASP_SIM_STRICT_CONTACT=1
    BRAIN_ARGS="$BRAIN_ARGS -p hand_window_settle:=true -p pregrasp_m:=0.075 -p hand_descend_time_s:=1.1 \
      -p grasp_pad_track_max_m:=0.03 -p hand_lateral_tol_m:=0.012 -p hand_descend_force_n:=20.0 \
      -p hand_touch_close_m:=0.003 -p grip_pinch_n:=25.0 -p grasp_turn_clearance:=true \
      -p follow_goal_band_xy_m:=0.003 -p follow_goal_band_z_m:=0.004 -p grasp_camera_3d:=true \
      -p rot_omega:=6.0 -p target_omega:=15.0 -p approach_omega:=7.5"
    POSE_ARGS="$POSE_ARGS -p rules_unique:=true -p rules_stand_from_palm:=true -p rules_settle_s:=0.2 \
      -p rules_wait:=true -p rules_full_slice:=true -p rules_tilt_w:=1.2 -p rules_fingers_min_deg:=20.0 \
      -p closing_wrist_radius_m:=0.033 -p rules_sphere:=true -p rules_retry_s:=0.55 -p rules_cross_view:=true \
      -p rules_palm_filter:=true -p propagate_s:=0.20 -p rules_keep_published:=true"
fi
if [[ $FR3_PROFILE == seconda_vista ]]; then
    BRAIN_ARGS="$BRAIN_ARGS -p hand_descend_time_s:=1.05 -p grasp_view_back_m:=0.065"
    POSE_ARGS="$POSE_ARGS -p rules_cross_delay_s:=1.0"
fi
export BRAIN_ARGS="$BRAIN_ARGS $BRAIN_PLUS"   # BRAIN_PLUS: brain settings on top (A/B)
dump="-p rules_dump_dir:=/ros2_ws/src/risultati/regole_dump_nodo/$LABEL"
if [[ ${GRASP_SIM_COMPACT:-0} == 1 ]]; then
    # Skip observer video, cloud archives and unused D455 colour. Retain the
    # subscribed camera streams, joint logs, force samples and every lockstep barrier.
    unset GRASP_SIM_VIDEO
    dump=""
fi
export POSE_EXTRA="$POSE_ARGS $dump $POSE_PLUS"
exec python3 simula.py "$LABEL" 2 "${2:-0}"
