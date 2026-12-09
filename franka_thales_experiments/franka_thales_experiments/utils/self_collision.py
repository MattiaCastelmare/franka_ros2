"""Self-collision capsules of the robot URDF (<link>_sc links, added by robot_description.urdf_xml from
fr3_complete.yaml) and the segment / segment distance math. A capsule = segment in its link frame + radius;
surface distance = segment distance - r_A - r_B. Pure numpy."""

# TODO[LEGACY]: imported only by test/test_cbf_hard_constraints.py | confidence: medium | superseded-by: none | flagged: 2026-09-01

from __future__ import annotations



from franka_thales_experiments.utils.constants import NUM_JOINTS


# ── URDF parsing ─────────────────────────────────────────────────────────────


# ── Pair selection ───────────────────────────────────────────────────────────

#: Chain index of the tool (flange, TCP, gripper): one past the last joint's link.
TOOL_INDEX = NUM_JOINTS + 1


# ── Segment/segment distance ─────────────────────────────────────────────────

