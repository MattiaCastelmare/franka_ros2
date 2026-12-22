"""22/12/2026: the wrist locked (ruckig_follower lock_joint7_rad): position and tilt without joint 7, the turn about the tool's axis left free."""
import numpy as np

from franka_thales_experiments.nodes.ruckig_follower import ik_step, tilt_task
from franka_thales_experiments.utils.robot_description import joint_names, tcp_frame, urdf_xml
from franka_thales_experiments.utils.urdf_chain import KinematicChain

HOME = np.array([-0.0101, -0.6979, 0.0071, -2.3598, 0.0022, 1.5687, 0.6939])


def test_reaches_the_point_upright_with_joint7_still():
    c = KinematicChain.from_urdf(urdf_xml(), 'base', tcp_frame())
    cols = [c.joint_names.index(j) for j in joint_names()]
    lo, hi = np.array(c.lower)[cols] + 0.1, np.array(c.upper)[cols] - 0.1
    lo[6] = hi[6] = HOME[6]
    w = np.array([1.0, 1.0, 1.0, 0.1, 0.1, 0.1])

    def fk(q):
        x = np.zeros(c.n_joints)
        x[cols] = q
        return c.forward(x), c.jacobian(x)[:, cols]
    T0 = fk(HOME)[0]
    for d in ([0.15, 0.0, 0.05], [0.0, 0.25, 0.0], [0.05, -0.25, -0.1], [0.2, 0.15, -0.1]):
        q = HOME.copy()
        for _ in range(80):
            F, J = fk(q)
            J5, e5, w5 = tilt_task(F, J, np.r_[T0[:3, 3] + d - F[:3, 3], np.cross(F[:3, 2], T0[:3, 2])], w)
            q = ik_step(J5, e5, w5, q, lo, hi)
        F = fk(q)[0]
        assert q[6] == HOME[6]
        assert np.linalg.norm(F[:3, 3] - T0[:3, 3] - d) < 2e-3
        assert np.degrees(np.arccos(np.clip(F[:3, 2] @ T0[:3, 2], -1, 1))) < 2.0
