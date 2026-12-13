# FR3 hand-over grasp: the final configuration (12/12/2026), the same on the real robot and in the twin.
#   source config/grasp_fr3_finale.sh ; ros2 launch franka_thales_experiments handover.launch.py grasp_method:=rl behavior:=grasp ...
#   (twin: tools/fr3_twin/gemello.sh)
# Twin, 88 hand-overs with the real tracker / mask error models (report 09 .../maschera_mano_e_colore_gemello_2026-12-12.md, run RU):
# 88 % held, 67 % held within 5 s (median 4.0 s), no force on the hand over 10 N.
#
# The grasp node (grasp_pose_rl.py): the network (policy mm9 + evaluator gq5d7) proposes while the person approaches; once the hand
# is still the rules (utils/grasp_rules.py) decide ONE grasp on the best D405 view, the evaluator vetoes. Perception of the decision:
# the hand-object net's hands mask off the object, hand/object colour on the mask border, D455 points for the sides the D405 does not
# see; afterwards the grasp follows the object the D405 sees (translation-only ICP).
M=/ros2_ws/src/franka_experiments/models/rl_grasp
export HANDOVER_OBJ_CONF=0.3
export POSE_ARGS="-p propagate_s:=3.0 -p reject_s:=4.0 -p approach_thresh_deg:=85.0 -p cuda_graph:=true -p fuse_s:=0.5 \
 -p executor_overshoot_m:=0.0 -p cut_fallback_s:=1.0 -p rim_v2:=true -p palm_top_deg:=20.0 -p rim_bonus:=0.3 -p wake_on_detection:=true \
 -p policy_path:=$M/policy_mm9.pt -p gq5_dir:=$M/gq5d7 -p gq5_cw:=3.0 -p gq5_trt:=none -p policy_offset_m:=0.08 \
 -p wall_v2:=true -p palm_v2:=true -p h2r_candidates:=cupline,edge,palmaxis,boxside,parts,recentre \
 -p gq5_kp:=true -p gq5_vec:=true -p temporal:=true -p temporal_lockn:=3 -p temporal_lock:=0.9 -p tracker_min_hz:=27.0 \
 -p hand_surface_gap_m:=0.01 -p d455_skeleton_gap_m:=0.01 -p reach_rank_top_k:=8 -p min_obj_depth_m:=0.105 \
 -p rules_mode:=true -p rules_hands_mask:=true -p rules_color:=true -p rules_d455:=true -p rules_track:=true -p rules_wide_thin:=0.045 \
 -p rules_settle_s:=0.3 -p rules_gap_s:=2.5"
# The brain (handover_manager): no new offer with the rules (the veto's score sits under the re-offer threshold); the committed grasp
# changes only with its heading, its pad on the grasp node's poses; the standoff approach with a dead band on the goal; the heading
# kept (the other only if not feasible / clearly better); a 1.45 s descent from 10 cm; no touch stop in the descent
# (13/12: twin, 88 hand-overs: held 77 % with the 35 N stop, 88 % without: hand_descend_force_n 0); the observer's states: no
# descent while the hand comes or goes, a descent aborted when the hand is withdrawn (twin OB: the same 88 hand-overs as without); a missed grasp tried again from the standoff (as the KUKA).
export BRAIN_ARGS="-p reoffer_below:=0.0 -p reoffer_score_s:=2.0 -p grasp_commit:=true -p grasp_commit_abs_pad:=true \
 -p grasp_pad_track:=true -p grasp_descend_refine:=false -p hand_lateral_tol_m:=0.0 -p hand_descend_force_n:=0.0 \
 -p grasp_abort_on_retreat:=true -p grasp_descend_on_hold:=true \
 -p grasp_standoff_goal:=true -p grasp_standoff_wait_s:=0.5 -p grasp_standoff_keep:=true -p grasp_standoff_tol_m:=0.015 \
 -p grasp_standoff_deg:=15.0 -p pregrasp_m:=0.10 -p rot_rate_deg_s:=120.0 -p hand_descend_time_s:=1.45 -p grasp_settle_s:=0.15 \
 -p grasp_retry_grace_s:=4.0 -p grasp_heading_sticky_s:=3.0 -p grasp_heading_rare:=true \
 -p follow_goal_band_xy_m:=0.01 -p follow_goal_band_z_m:=0.015 -p grasp_descend_palm_deadband_m:=0.02 -p hand_grip_wide_m:=0.015 \
 -p hand_block_close_m:=0.03 -p view_offset_prior_radial_m:=0.0 -p camera_center:=1.0 -p view_m:=0.20 -p over_object_m:=0.08 \
 -p grasp_camera_xy:=[0.059,-0.011]"
echo "grasp: final FR3 configuration (rules + gq5d7, see config/grasp_fr3_finale.sh)"
