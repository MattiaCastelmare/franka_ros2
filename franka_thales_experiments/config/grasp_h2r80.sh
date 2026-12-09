# 5/12/2026: the FR3 grasp node in the configuration that reached 80.2 % on the never-seen test2 objects of the H2R bench
# (evaluator gq5h8, policy mm9, every hand-aware candidate, the evaluator seeing the 21 hand points and the palm -> object
# axis). Usage, before the launch:   source config/grasp_h2r80.sh
#   ros2 launch franka_thales_experiments handover.launch.py grasp_method:=rl ...     (POSE_ARGS is appended to the defaults)
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export POSE_ARGS="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5h8 -p gq5_trt:=none -p policy_offset_m:=0.08 \
 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre \
 -p gq5_kp:=true -p gq5_vec:=true"
echo "grasp: H2R 80 % configuration (gq5h8 + mm9) in POSE_ARGS"
