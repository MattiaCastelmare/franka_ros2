#!/bin/bash
# 8/12/2026 00:05: the FR3 full twin (old pipeline, 11 objects x 2 offers, seed 0) for the 4 points of the user's queue, on an
# UNLOADED PC (gq5d2_twin11 of 7/12 ran beside 4 bench lanes: real-time factor 0.29, 57 HARD resets of the commander, 0/22 =
# invalid). Each run waits for: no bench.py in the container, load average < 6, >= 4 GB free.
#   T0  gq5d2_twin11            gq5d2, perfect mask (the redo)
#   T1b gq5d2_twin11_take       gq5d2, real mask, GRASP_SIM_OFFER_AT_TAKE=1 (the twin's own fix: the next person only after HOME)
#   T1  gq5d2_twin11_fix        T1b + executor: offer_zone_m 0.75 (lateral offers, the KUKA rule), joint_limit_margin_rad 0.15
#                               (limit-aware task solution, the KUKA follower), arm_guard_m 0.02 (whole arm vs the D455 skeleton)
#   T2  <cfg>_twin11_full       T1 + the node's temporal choice and relook as kept by the bench (node_config_7dic.env, written
#                               after out/coda_parallela.done and out/coda_mix.done)
cd "$(dirname "$0")"
R=../../risultati
H=../../.hand_tmp/h2r/out
quiet() {   # 8/12 05:20: also the bench queues' end (a run started at 05:12 in a gap between two bench jobs, load 10 after)
  until [ -f $H/coda_parallela.done ] && [ -f $H/coda_mix.done ] && [ -f $H/coda_parallela_resto.done ]; do sleep 120; done
  while docker exec franka_ros2 pgrep -f "bench.py (choose|roll)" >/dev/null 2>&1 || \
        [ "$(awk '{print int($1)}' /proc/loadavg)" -ge 6 ] || [ "$(free -m | awk 'NR==2{print $7}')" -lt 4000 ]; do sleep 60; done
}
M=/ros2_ws/src/franka_experiments/models/rl_grasp
P="-p policy_path:=$M/policy_mm9.pt -p policy_offset_m:=0.08 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre -p gq5_kp:=true -p gq5_vec:=true"
FIX="-p offer_zone_m:=0.75 -p joint_limit_margin_rad:=0.15 -p arm_guard_m:=0.02"
REAL=/ros2_ws/src/.hand_tmp/h2r/out/mask_error_model_active_c0.5.json
run() {   # label, POSE_EXTRA, EXEC_EXTRA, extra env
  [ -f $R/$1.json ] && return
  quiet
  echo "$(date '+%H:%M') start $1" >> $R/gemello_7dic.log
  env $4 TIMEOUT_S=3600 POSE_EXTRA="$2" EXEC_EXTRA="$3" nice -n 5 python3 simula.py $1 2 0 > $R/$1.out 2>&1
  echo "$(date '+%H:%M') end $1 $(tail -1 $R/$1.out)" >> $R/gemello_7dic.log
}
run gq5d2_twin11 "$P -p gq5_dir:=$M/gq5d2" "" ""
run gq5d2_twin11_take "$P -p gq5_dir:=$M/gq5d2" "" "GRASP_SIM_REAL_MASK=$REAL GRASP_SIM_OFFER_AT_TAKE=1"
run gq5d2_twin11_fix "$P -p gq5_dir:=$M/gq5d2" "$FIX" "GRASP_SIM_REAL_MASK=$REAL GRASP_SIM_OFFER_AT_TAKE=1"
until [ -f node_config_7dic.env ]; do sleep 120; done
source node_config_7dic.env   # NODE_LABEL, NODE_POSE (evaluator + temporal flags), NODE_EXEC (relook), NODE_MASK (mask model)
run ${NODE_LABEL}_twin11_full "$P $NODE_POSE" "$FIX $NODE_EXEC" "GRASP_SIM_REAL_MASK=${NODE_MASK:-$REAL} GRASP_SIM_OFFER_AT_TAKE=1"
touch $R/gemello_7dic.done
