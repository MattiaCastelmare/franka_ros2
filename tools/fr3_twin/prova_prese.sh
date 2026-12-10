#!/bin/bash
# 10/12/2026 evening (the user: "how do we go faster?"): the grasp node's RULES tried offline, without the twin's physics.
# A twin bag recorded with BAG_FRAMI=1 (D405 frames, tracker, tf) is played into a fresh grasp node with the given parameters; the
# grasps it publishes are scored against the object and the hand in the bag (valuta_prese.py): centre offset, fingers to the D455
# skeleton, wrist reach. Open loop (the robot in the bag does not react): it ranks rules, the twin still confirms them.
# usage: prova_prese.sh <bag dir in risultati> <label> [extra -p params for the grasp node...]
#   e.g. prova_prese.sh bag_f34_s0_1 base
#        prova_prese.sh bag_f34_s0_1 centro "-p centroid_pref:=1.0 -p hand_far_m:=0.05"
set -e
BAG=$1; LAB=$2; EXTRA=$3
DOM=${DOMINIO:-120}
OUT=/ros2_ws/src/risultati/prova_prese/${BAG}_${LAB}
source ../../franka_thales_experiments/config/grasp_lab_9dic.sh
POSE="-p propagate_s:=3.0 -p reject_s:=4.0 -p approach_thresh_deg:=85.0 -p cuda_graph:=true -p fuse_s:=0.5 -p executor_overshoot_m:=0.0 \
-p cut_fallback_s:=1.0 -p rim_v2:=true -p palm_top_deg:=20.0 -p rim_bonus:=0.3 -p wake_on_detection:=true \
$POSE_ARGS -p hand_surface_gap_m:=0.01 -p d455_skeleton_gap_m:=0.01 $EXTRA"
docker exec -e ROS_DOMAIN_ID=$DOM franka_ros2 bash -c "
source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash
mkdir -p /ros2_ws/src/risultati/prova_prese && rm -rf $OUT
cd /ros2_ws/src/risultati
python3 /ros2_ws/src/franka_thales_experiments/scripts/grasp_pose_rl.py pose --ros-args -p use_sim_time:=true $POSE > ${OUT}.node.log 2>&1 &
NODE=\$!
sleep 25   # models loaded
ros2 bag record -o $OUT /handover/grasp_pose > ${OUT}.rec.log 2>&1 &
REC=\$!
sleep 2
ros2 bag play $BAG --clock --remap /handover/grasp_pose:=/old/grasp_pose > ${OUT}.play.log 2>&1
sleep 2
kill -INT \$REC; sleep 2; kill \$NODE; wait \$NODE 2>/dev/null; true
python3 /ros2_ws/src/tools/fr3_twin/valuta_prese.py $BAG $OUT
"
