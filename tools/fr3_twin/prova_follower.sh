#!/bin/bash
# Prova del pianificatore FR3 nel gemello (1/12/2026): mujoco_world (FR3 a 1 kHz, controllore in coppia, limiti del firmware)
# + ruckig_follower di franka_thales_experiments + prova_follower.py (bersaglio a campana). Nel container franka_ros2, dominio 87.
#   ./prova_follower.sh [etichetta] [argomenti di prova_follower.py]   es.  ./prova_follower.sh base --amp 0.2 --period 4
# Parametri del follower in piu': FOLLOWER_ARGS="-p kp_ref:=50.0 ..."
L=${1:-prova}; shift
NAME=${FR3_CONTAINER:-franka_ros2}
docker exec -e ROS_DOMAIN_ID=87 -e ROS_LOCALHOST_ONLY=1 -e GRASP_SIM_FR3_LIMITS=1 -e OPENBLAS_NUM_THREADS=1 $NAME bash -lc "
source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && cd /ros2_ws/src && mkdir -p risultati
python3 grasp_sim/mujoco_world.py --ros-args -p use_sim_time:=true -p viewer:=false > risultati/pf_${L}_world.log 2>&1 &
W=\$!; sleep 6
ros2 run franka_thales_experiments ruckig_follower --ros-args -p use_sim_time:=true ${FOLLOWER_ARGS} > risultati/pf_${L}_follower.log 2>&1 &
F=\$!
timeout 600 python3 tools/fr3_twin/prova_follower.py --out risultati/pf_${L}.npz $*
kill -INT \$F \$W; sleep 2; kill -9 \$F \$W 2>/dev/null; true"
