"""Bounded local IK for ranking grasps; the executor remains the reachability gate."""

import numpy as np
import pinocchio as pin

from .kinematics import compute_arm_jacobian, so3_log


def closest_gripper_rotation(rotation, reference):
    """Choose between the two equivalent parallel-jaw orientations."""
    flipped = rotation @ np.diag([-1.0, -1.0, 1.0])
    return max((rotation, flipped), key=lambda r: np.trace(r @ reference.T))


class GraspReachability:
    def __init__(self, model, joint_ids, frame_id, iterations=24):
        self.model, self.data = model, model.createData()
        self.joint_ids, self.frame_id = joint_ids, frame_id
        self.q_ids = [model.joints[j].idx_q for j in joint_ids]
        self.iterations = iterations

    def solve(self, q_start, position, rotation):
        q = q_start.copy()
        lo = self.model.lowerPositionLimit[self.q_ids] + 0.05
        hi = self.model.upperPositionLimit[self.q_ids] - 0.05
        for _ in range(self.iterations):
            jac = compute_arm_jacobian(self.model, self.data, q, self.frame_id, self.joint_ids)
            pin.updateFramePlacement(self.model, self.data, self.frame_id)
            pose = self.data.oMf[self.frame_id]
            error = np.r_[position - pose.translation, so3_log(rotation @ pose.rotation.T)]
            if np.linalg.norm(error[:3]) < 0.005 and np.linalg.norm(error[3:]) < np.radians(3):
                if np.any(q[self.q_ids] < lo) or np.any(q[self.q_ids] > hi):
                    return None
                return q
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
            step *= min(1.0, 0.15 / max(np.max(np.abs(step)), 1e-9))
            q[self.q_ids] = np.clip(q[self.q_ids] + step, lo, hi)
        return None

    def tcp_rotation(self, q):
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacement(self.model, self.data, self.frame_id)
        return self.data.oMf[self.frame_id].rotation.copy()

    def factors(self, q, positions, rotations):
        reference = self.tcp_rotation(q)
        factors = np.full(len(positions), 0.2)
        for i, (p, r) in enumerate(zip(positions, rotations)):
            r = closest_gripper_rotation(r, reference)
            goal = self.solve(q, p, r)
            if goal is None:
                continue
            # Try the executor's shorter pregrasp, from the goal along the same branch.
            pre = self.solve(goal, p - 0.08 * r[:, 2], r)
            if pre is None:
                continue
            change = np.maximum(np.abs(goal[self.q_ids] - q[self.q_ids]),
                                np.abs(pre[self.q_ids] - q[self.q_ids]))
            # Includes joint 7; a Cartesian half-turn equivalence is not joint wrapping.
            factors[i] = np.exp(-0.15 * change.max() - 0.15 * change[-3:].max())
        return factors
