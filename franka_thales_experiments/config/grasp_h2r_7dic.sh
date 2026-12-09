# 8/12/2026: the FR3 grasp node in the configuration the H2R bench kept on mean and worst subgroup (real tracker + real mask,
# 30 frames: our offers 83.2-84.3 %, unseen people 80.2 %): evaluator gq5d2 + policy mm9 + hand-aware candidates + the choice
# over the frames (memory of the best grasps, consensus score, a grasp locked only after 3 frames). The executor's relook
# (relook_s) exists only in the old pipeline's handover_grasp_wait.py. The detector at 0.3 with the active-hand rule.
#   source config/grasp_h2r_7dic.sh ; ros2 launch franka_thales_experiments handover.launch.py grasp_method:=rl ...
# 9/12: -p tracker_min_hz:=27.0 (the real tracker drops ~5 % of frames: below the default rate the node paused 2 s after
# each drop and in the twin never published a grasp)
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export HANDOVER_OBJ_CONF=0.3
export POSE_ARGS="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5d2 -p gq5_trt:=none -p policy_offset_m:=0.08 \
 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre \
 -p gq5_kp:=true -p gq5_vec:=true -p temporal:=true -p temporal_lockn:=3 -p temporal_lock:=0.9 -p tracker_min_hz:=27.0"
echo "grasp: gq5d2 + mm9 + memory across frames / 3-view lock in POSE_ARGS; HANDOVER_OBJ_CONF=0.3"
