#!/bin/bash
# 22/12/2026: the FR3 twin with the lab run's own settings (fast7 profile). lab = fake hand, descent stopped 10 cm before (scripts/franka_voice.sh
# NOGRIPPER=1); base = the real hand. The D405 on its real mount; SCOTCH=1: where it was taped on 22/12.
#   tools/fr3_twin/prova_lab.sh LABEL DOMAIN CPUS lab|base can,ball
# label domain cpus kind(lab|base) objects
cd "$(dirname "$0")/../.." || exit 1; P=/ros2_ws/install/franka_thales_experiments/share/franka_thales_experiments/config/params/profiles
export FR3_CONTAINER=franka_labs009 GRASP_SIM_COMPACT=1 GRASP_SIM_GRASP_FORCE_N=35 GRASP_SIM_FEASIBLE=1 GRASP_SIM_LOCKSTEP_FAST=1 GRASP_SIM_THIN_R_M=0.006 GRASP_SIM_PRESENT=1 GRASP_SIM_TURN_DEG=30 GRASP_SIM_READY_MAX_S=1.5 GRASP_SIM_NOSLIP=5 GRASP_SIM_STRICT_CONTACT=1 FR3_PROFILE=lab TIMEOUT_S=${TIMEOUT_S:-560} OGGETTI=$5
F=$(source franka_thales_experiments/config/grasp_fr3_finale.sh >/dev/null; echo "$BRAIN_ARGS")
export BRAIN_PLUS="--params-file $P/fast7_follow.yaml $F" FOLLOWER_PLUS="--params-file $P/fast7_follower.yaml $FOLLOWER_EXTRA"
[ $4 = lab ] && export GRASP_SIM_FAKE_HAND=1 BRAIN_PLUS="$BRAIN_PLUS -p hand_service:=/fake_hand/set_gripper -p hand_joint_states_topic:=/handover/fake_hand/joint_states -p grasp_stop_short_m:=0.10"
[ "${SCOTCH:-0}" = 1 ] && export FR3_D405_EXTRINSICS=/ros2_ws/src/franka_thales_experiments/config/d405_extrinsics_scotch_22-12.yaml
export BRAIN_PLUS="$BRAIN_PLUS $EXTRA"   # EXTRA: more brain arguments, for comparisons
# NUDO=1: the twin's own motion settings, none of the lab's (fast7, slow target): what the lab settings cost
[ "${NUDO:-0}" = 1 ] && export BRAIN_PLUS="$EXTRA" FOLLOWER_PLUS="$FOLLOWER_EXTRA"
export FR3_PROFILE=${PROFILO:-$FR3_PROFILE}
tools/fr3_twin/gemello.sh $1 ${SEME:-0} $2 $3
