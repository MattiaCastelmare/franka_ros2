#!/bin/bash
cd ~/Desktop/franka_ros2/tools/fr3_twin
export GRASP_SIM_GIVE_TIMEOUT_S=15 GRASP_SIM_FORCE_HOME_S=1 BAG_FRAMI=1 PIPELINE=franka GRASP_SIM_OBJECT_IN_HAND=1 GRASP_SIM_OFFER_AT_TAKE=1 GRASP_SIM_TRACKER_RTMW=1 GRASP_SIM_TRK_DROP=0.05 \
  GRASP_SIM_REAL_MASK=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json GRASP_SIM_CMD_EACH_OFFER=1 GRASP_SIM_ZNEAR_M=0.02 GRASP_SIM_TRK_RHO=0.93 GRASP_SIM_PROFILE=1 \
  VIEWER=false GIUNTI=1 BAG=1 OGGETTI=mouse,ball,screwdriver,pen,cup,hammer DOMINIO=90 GRASP_SIM_FEASIBLE=0 FR3_CPUS=16-23 GRASP_SIM_GRIP_DEBUG=1 DISPLAY=$DISPLAY
source ../../franka_thales_experiments/config/grasp_lab_9dic.sh
BRAIN_ARGS="$BRAIN_ARGS -p hand_descend_force_n:=0.0 -p grasp_descend_refine:=false -p hand_lateral_tol_m:=0.0 -p grasp_pad_track:=false -p grasp_commit:=true -p grasp_standoff_goal:=true -p grasp_standoff_wait_s:=1.0 -p grasp_standoff_tol_m:=0.015 -p grasp_standoff_deg:=15.0"; export BRAIN_ARGS   # 10/12 17:15 lean FR3 brain: no touch stop, no heading refine, no lateral gate, no D405 pad tracking
TIMEOUT_S=3000 POSE_EXTRA="$POSE_ARGS -p hand_surface_gap_m:=0.01 -p d455_skeleton_gap_m:=0.01 -p thumb_gap_m:=0.015" python3 simula.py v34_s1_1 2 1
