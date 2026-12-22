# Settings of the parallel twin runs (analisi/parallelo.py), 21/12/2026: CE + palm_top 45, the person turned to the robot, rigid thin
# round parts, and the hand taking the object at most 1.5 s after the offer. source it, do not run it.
_R=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
eval "$(sed -n "s/^    export \(BRAIN_PLUS\|POSE_PLUS\|FR3_PROFILE\)=/export \1=/p" "$_R/tools/fr3_twin/profili/CE.sh")"
export POSE_PLUS="$POSE_PLUS -p palm_top_deg:=45.0"
export GRASP_SIM_COMPACT=1 GRASP_SIM_GRASP_FORCE_N=35 GRASP_SIM_FEASIBLE=1 GRASP_SIM_LOCKSTEP_FAST=1 GRASP_SIM_THIN_R_M=0.006 \
  GRASP_SIM_PRESENT=1 GRASP_SIM_TURN_DEG=30 GRASP_SIM_READY_MAX_S=1.5
export GRASP_SIM_NOSLIP=${GRASP_SIM_NOSLIP:-5}   # 21/12 evening: no creep of the gripped object (mujoco_world.build_model)
