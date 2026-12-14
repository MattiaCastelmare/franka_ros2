#!/bin/bash
# The FR3 twin with the final grasp configuration (config/grasp_fr3_finale.sh, the same as the real robot's):
# 22 hand-overs (11 objects x 2) with the real tracker / mask / hands-mask error models, lockstep (same seed = same run).
#   tools/fr3_twin/gemello.sh LABEL [SEED=0] [ROS_DOMAIN=89] [CPUS=0-15]
# Results: risultati/LABEL.{log,json,jsonl}, joints_LABEL.npz, video/LABEL.mp4; analysis: tools/fr3_twin/analisi/
# One twin at a time on a 13 GB PC (two twins + desktop work fill the RAM); two in parallel need different ROS domains.
cd "$(dirname "$0")"
LABEL=${1:?usage: gemello.sh LABEL [SEED] [ROS_DOMAIN] [CPUS]}
export DOMINIO=${3:-89} FR3_CPUS=${4:-0-15}
export VIEWER=false GIUNTI=1 TIMEOUT_S=${TIMEOUT_S:-3000} DISPLAY=$DISPLAY \
  OGGETTI=${OGGETTI:-mouse,ball,screwdriver,pen,cup,hammer,watch,cube,box,can,bottle} FOLLOWER_ARGS="-p rate:=200.0" \
  GRASP_SIM_LOCKSTEP=1 GRASP_SIM_TICK_MS=5 GRASP_SIM_PROFILE=1 GRASP_SIM_GRIP_DEBUG=1 GRASP_SIM_TRK_DROP=0.05 GRASP_SIM_TRK_RHO=0.93 GRASP_SIM_ZNEAR_M=0.02 \
  GRASP_SIM_REAL_MASK=${REAL_MASK-/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json} \
  GRASP_SIM_MODE_FOR=watch:onfingers,bottle:onfingers \
  GRASP_SIM_GIVE_TIMEOUT_S=15 GRASP_SIM_FORCE_HOME_S=1 GRASP_SIM_VIDEO=/ros2_ws/src/risultati/video/$LABEL.mp4
source ../../franka_thales_experiments/config/grasp_fr3_finale.sh
export BRAIN_ARGS="$BRAIN_ARGS $BRAIN_PLUS"   # BRAIN_PLUS: brain settings on top (A/B)
export POSE_EXTRA="$POSE_ARGS -p rules_dump_dir:=/ros2_ws/src/risultati/regole_dump_nodo/$LABEL $POSE_PLUS"   # POSE_PLUS: grasp-node settings on top (A/B)
exec python3 simula.py "$LABEL" 2 "${2:-0}"
