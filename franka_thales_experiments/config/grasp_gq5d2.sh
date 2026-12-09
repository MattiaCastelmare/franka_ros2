# 7/12/2026: the FR3 grasp node with the evaluator gq5d2 (DAgger on every bench label + the real tracker / real mask rounds +
# the HandoverSim s1 TRAIN hands; bench, real tracker + real mask: val 72.2, test 72.0, test2 75.7, test3 72.4, unseen people
# 75.0; with the 30-frame memory choice of 7/12, not yet in this node: val 80.4, test2 84.8, unseen people 79.4).
# Same inputs as gq5h8 (the 21 hand points and the palm -> object axis), same candidates. Usage, before the launch:
#   source config/grasp_gq5d2.sh ; ros2 launch franka_thales_experiments handover.launch.py grasp_method:=rl ...
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export POSE_ARGS="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5d2 -p gq5_trt:=none -p policy_offset_m:=0.08 \
 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre \
 -p gq5_kp:=true -p gq5_vec:=true"
echo "grasp: evaluator gq5d2 + mm9 in POSE_ARGS"
