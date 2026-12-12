"""Can the task start from where the arm is, or must it go to the work pose first? (from kuka-thales)

The pick & place commander starts from the measured TCP with a Cartesian RISE_TO_HOME to the task
home (the TCP at q_home, z_offset higher), under the safety filter; it
refuses, holding the arm, beyond max_start_gap (pick_place.yaml). The circular task runs a
straight approach from the TCP and keeps the orientation it finds. After hand guiding the arm can
be anywhere, so voice_commander asks this before a start: near enough → the task from here; else
work first (pose_server).

Near = all of
  - joint_1 within j1_tol of q_home's (a base turned by hand puts the elbow far from the task's posture);
  - the TCP within max_gap of the task home (under the commander's max_start_gap);
  - the tool orientation within max_angle of the one at the task home (the circle keeps what
    it finds; pick & place would rotate the tool back during the rise).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


@dataclass
class TaskStartCheck:
    q_home: np.ndarray          # the task's posture (pick_place.yaml null_space.q_home)
    z_offset: float             # [m] task home above the TCP at q_home
    max_gap: float              # [m]
    j1_tol: float               # [rad]
    max_angle: float            # [rad]
    model: object = None
    data: object = None
    frame: int = -1
    joint_ids: Tuple[int, ...] = ()

    @classmethod
    def from_config(cls, max_gap: float, j1_tol: float, max_angle_deg: float,
                    pick_place_yaml: str = '') -> 'TaskStartCheck':
        import yaml
        import os
        from ament_index_python.packages import get_package_share_directory
        from franka_experiments.utils import kinematics
        path = pick_place_yaml or os.path.join(get_package_share_directory('franka_experiments'), 'config',
                                               'pick_place.yaml')
        with open(path, encoding='utf-8') as fh:
            cfg = yaml.safe_load(fh)
        geometry = cfg.get('geometry', {})
        model, data = kinematics.load_pinocchio_model(kinematics.generate_urdf_from_xacro())
        frame = kinematics.resolve_frame_id(model, 'fr3_hand_tcp')
        # the commander refuses beyond max_start_gap: stay under it
        gap = min(float(max_gap), 0.9 * float(geometry.get('max_start_gap', max_gap)))
        return cls(q_home=np.asarray(cfg['null_space']['q_home'], dtype=float),
                   z_offset=float(geometry.get('z_offset', 0.0)), max_gap=gap,
                   j1_tol=float(j1_tol), max_angle=math.radians(float(max_angle_deg)),
                   model=model, data=data, frame=frame,
                   joint_ids=tuple(kinematics.resolve_arm_joint_ids(model)))

    def _tcp(self, q):
        import pinocchio as pin
        q_full = pin.neutral(self.model)
        for k, jid in enumerate(self.joint_ids):
            q_full[self.model.joints[jid].idx_q] = q[k]
        pin.framesForwardKinematics(self.model, self.data, q_full)
        placement = self.data.oMf[self.frame]
        return placement.translation.copy(), placement.rotation.copy()

    def near(self, q: Sequence[float]) -> Tuple[bool, str]:
        """(near, why) for the measured joints q (fr3_joint1 ... fr3_joint7)."""
        q = np.asarray(q, dtype=float)
        dj1 = abs(math.remainder(q[0] - self.q_home[0], 2.0 * math.pi))
        if dj1 > self.j1_tol:
            return False, f'base {math.degrees(dj1):.0f} deg from the task'
        p_home, R_home = self._tcp(self.q_home)   # the FR3's task home does not turn with the base
        p_home = p_home + np.array([0.0, 0.0, self.z_offset])
        p, R = self._tcp(q)
        gap = float(np.linalg.norm(p - p_home))
        if gap > self.max_gap:
            return False, f'TCP {gap * 100:.0f} cm from the task start'
        cos = (np.trace(R_home.T @ R) - 1.0) / 2.0
        angle = math.acos(max(-1.0, min(1.0, cos)))
        if angle > self.max_angle:
            return False, f'tool turned {math.degrees(angle):.0f} deg'
        return True, f'TCP {gap * 100:.0f} cm from the task start, tool {math.degrees(angle):.0f} deg'
