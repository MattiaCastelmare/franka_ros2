# FR3 hand-over grasp, 23/12/2026: grasp_fr3_finale.sh (unchanged) plus what the twin of the lab gave on the three sets of offers.
#   source franka_thales_experiments/config/grasp_fr3_23dic.sh ; ./scripts/franka_voice.sh      (the script keeps the settings it finds)
#   (twin: tools/fr3_twin/prese_lab/vasca.py and tools/fr3_twin/prese_lab/giro_finale_23dic.json, variant Y4)
# A complete hand-over: object held, closed within 7 s, contact under 30 N, hand under 10 N, no new offer. Simulation, not the real robot:
# lab 19 and 19 of 22 (two seeds), 66 of 76, two series of 146 (55 objects, 40 never seen) 117 and 117 = 80.1 %; cards 14 of 28; without the policy 71 instead of 83 % (412 offers); a can about 2 of 3
. "$(dirname "${BASH_SOURCE[0]}")/grasp_fr3_finale.sh" > /dev/null || return 1
# - the decided grasp stays where it is while the object stays (the tracked palm moved it by 1.4 cm in the median, frozen 0.37)
POSE_ARGS="$POSE_ARGS -p propagate_s:=0.3 -p rules_track_freeze:=true -p rules_object_still_m:=0.008 -p republish_still_m:=0.06 -p republish_flow:=false"
# - what the rules look at: the gripper's own shape, the whole depth of the object between the fingers, only grasps the network's format can carry,
#   the faces of the object (square closings), hollow objects on their rim
POSE_ARGS="$POSE_ARGS -p rules_body_mesh:=true -p rules_full_slice:=true -p rules_in_range:=true -p rules_face_w:=0.85 -p rules_hollow_s:=2.0"
# - the evaluator orders and never leaves without a grasp; a good one is taken at once, a bad one waits 0.3 s for a better view
POSE_ARGS="$POSE_ARGS -p rules_min_score:=0.0 -p rules_others_min_score:=0.3 -p rules_good_score:=0.3 -p rules_good_any:=true -p rules_true_score:=true -p rules_bad_s:=0.3 -p rules_policy_fill:=base -p rules_lead_s:=0.6"
# - cans and bottles across their axis, from the side of the body or through the lid: 4 different ways of the first kind and 2 of the second,
#   5 mm from the hand at least (they ask no more room than the others: the bones already have 6 mm)
POSE_ARGS="$POSE_ARGS -p rules_body:=true -p rules_body_score:=1.0 -p rules_body_clear_m:=0.005 -p rules_body_varied:=true -p rules_body_gap_m:=0.065"
# - the decided grasp brought to the middle of what the next five views see between the fingers, 1.5 cm at most, never nearer the hand
POSE_ARGS="$POSE_ARGS -p rules_recentre_m:=0.015"
# - held on its side (cards): square closings there too, no finger of the giver between the jaws while they close, the D455's hand bones when
#   the wrist camera does not see them for 0.3 s
POSE_ARGS="$POSE_ARGS -p rules_face_any:=true -p rules_closing_margin_m:=0.003 -p rules_closing_nz:=0.6 -p rules_cross_any:=true -p rules_d455_bones_s:=0.3"
# - with the palm on its side: only grasps the gripper can reach past the hand; a thin flat object only with
#   grasps the arm can reach (IK);
#   with two of the rules' grasps approved, another one no longer takes over for a moment of low scores
POSE_ARGS="$POSE_ARGS -p rules_palm_filter:=true -p rules_palm_inside_deg:=5.0 -p rules_palm_filter_nz:=0.6 -p rules_thin_side:=true -p rules_hold_n:=2 -p rules_thin_reach:=true"
# - to the standoff up and over where the object WILL be in 0.6 s: an object still being lifted met the open fingers at 100-1000 N
BRAIN_ARGS="$BRAIN_ARGS -p over_lead_s:=0.6"
# - the descent begins with the hand and the object still, waits 5.5 cm over the grasp until the tool is within 8 mm beside it
BRAIN_ARGS="$BRAIN_ARGS -p grasp_wait_still_m_s:=0.10 -p grasp_wait_object_still_m:=0.03 -p grasp_descend_wait_m:=0.055 -p hand_lateral_tol_m:=0.008"
# - one grasp at a time, its place from the median of the last poses that agree
BRAIN_ARGS="$BRAIN_ARGS -p grasp_commit_n:=3 -p grasp_commit_abs_pad_s:=0.55 -p grasp_lock_remembers:=true -p grasp_pad_track_max_m:=0.020 -p grasp_pad_track_min_n:=5 -p grasp_pad_track_s:=0.45 -p grasp_camera_3d:=true"
# - contact: over 6 N the descent holds and slides off the edge, 2 cm at most
BRAIN_ARGS="$BRAIN_ARGS -p hand_soft_n:=6.0 -p hand_soft_v_m_s:=0.06 -p hand_soft_max_m:=0.02 -p hand_soft_first:=true"
# - Franka Hand: thin objects are not 'empty', 3 s for the closing; low and near offers allowed (CHECK the distance from the table first)
BRAIN_ARGS="$BRAIN_ARGS -p hand_empty_width_m:=0.0008 -p hand_grip_s:=3.0 -p d405_veto_d455_hits:=15 -p grasp_under_min_z:=true -p min_tcp_radius_m:=0.24"
# - the lift goes away from a palm that is 8 cm or more to the side (the pen pressed on the middle finger)
BRAIN_ARGS="$BRAIN_ARGS -p lift_palm_frac:=0.5 -p lift_palm_min_m:=0.08"
export POSE_ARGS BRAIN_ARGS
echo "grasp: FR3 configuration of 23/12 (see config/grasp_fr3_23dic.sh)"
