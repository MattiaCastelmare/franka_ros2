"""22/12/2026: grasp_rules.HAND_BODY_MESH, the Franka Hand's body as its mesh (off by default: the old box)."""
import numpy as np
from franka_experiments.utils import grasp_rules as GR


def test_default_is_the_old_box():
    assert GR.HAND_BODY is GR.HAND_BODY_OLD and GR.boxes(0.08)[0] == GR.HAND_BODY_OLD


def test_mesh_box_sees_a_thumb_under_the_body():
    thumb = np.array([[0.0, 0.03, -0.040]])   # 4 cm behind the TCP, beside the fingers: inside the real body, below the old box
    p, R = np.zeros(3), np.eye(3)
    old = GR.hand_clearance(p, R, thumb, 0.0)
    try:
        GR.HAND_BODY = GR.HAND_BODY_MESH
        new = GR.hand_clearance(p, R, thumb, 0.0)
    finally:
        GR.HAND_BODY = GR.HAND_BODY_OLD
    assert old > 0.0 > new
