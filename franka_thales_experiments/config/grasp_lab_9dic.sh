# 9/12/2026: the FR3 grasp with the evaluator chosen on the lab PC's deterministic bench (6 sets, 1521 scenes, the robot always goes
# down): gq5d5 (gq5d4's recipe + the real hand contacts of the 8 311 KUKA D405 dumps), alpha 3 in P(held) x (1 - P(contact))^alpha,
# ONE new offer when the first offer's grasp score is under 0.35. Bench: 7.8 % new offers, 86.8 % held, 3.1 % hand contacts
# (W.1 = grasp_h2r_7dic.sh: 83.1 % / 6.5 %). Report: report_handover/05_.../verifica_portatile_lavoro_lab_2026-12-09.md
#   source config/grasp_lab_9dic.sh ; ros2 launch franka_thales_experiments handover.launch.py grasp_method:=rl behavior:=grasp ...
# The rest as grasp_h2r_7dic.sh (gq5d2 config of 8/12): policy mm9, hand-aware candidates, memory across frames, 3-view lock,
# tracker_min_hz 27. gq5_trt:=none: the TensorRT engine cannot apply gq5_cw (the node falls back to torch anyway, with a warning).
# Note: with alpha 3 the scores are lower than with alpha 1 (the 0.9 lock and the bands are on this scale).
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export HANDOVER_OBJ_CONF=0.3
export POSE_ARGS="-p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5d5 -p gq5_cw:=3.0 -p gq5_trt:=none -p policy_offset_m:=0.08 \
 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre \
 -p gq5_kp:=true -p gq5_vec:=true -p temporal:=true -p temporal_lockn:=3 -p temporal_lock:=0.9 -p tracker_min_hz:=27.0 -p hand_surface_gap_m:=0.01 -p d455_skeleton_gap_m:=0.01"
# the brain (handover_manager): one new offer under 0.35, the next offer always taken
export BRAIN_ARGS="-p reoffer_below:=0.35 -p reoffer_score_s:=2.0"   # 10/12 17:05: the best score over 2 s (the bench: after ~10 views), not 0.5 s (twin: 20 of 30 re-offers at 0.30-0.35)
echo "grasp: gq5d5 + cw 3 + mm9 + memory / 3-view lock (POSE_ARGS); new offer under 0.35 (BRAIN_ARGS); HANDOVER_OBJ_CONF=0.3"
