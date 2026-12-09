"""Shared constants for franka_thales_experiments."""

from __future__ import annotations

NUM_JOINTS: int = 7
"""Number of arm joints on the FR3 (6 on the KUKA iisy)."""

JOINT_NAMES: list = [f'fr3_joint{i}' for i in range(1, NUM_JOINTS + 1)]
"""Ordered list of the FR3 arm joint names as they appear in the URDF
(must match robot.joint_names in fr3_complete.yaml)."""

TRACKING_TOPIC_SUFFIX: str = 'tracking_qdot'
"""Default suffix for the tracking velocity topic."""

AVOIDANCE_TOPIC_SUFFIX: str = 'avoidance_qdot'
"""Default suffix for the avoidance velocity topic."""

AUTO_SENTINEL: str = '__auto__'
"""Sentinel value that triggers auto-detection (e.g. joint_state_topic)."""
