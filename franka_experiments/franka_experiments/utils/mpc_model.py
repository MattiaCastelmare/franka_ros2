"""The robot model of the MPC (mpc_commander) on the FR3: forward kinematics of the arm at a configuration, the
Jacobians of its control points and of the tool points, and the self-collision pairs of the CBF's capsules
(numpy + pinocchio, no ROS).

Ported from kuka-thales (utils/mpc_model.py, 7/12/2026) with the FR3's own geometry:
  - control points: fr3_complete.yaml (human_utils.define_control_points), as human_distance and the CBF;
  - tool points of the workspace rows: the flange (fr3_link8) and the TCP (ee_frame);
  - self-collision: the *_sc capsules of franka_description (build_urdf_with_sc) and the pairs of
    fr3_control.yaml (self_collision_exclude_pairs, Franka's SRDF "Never" list).
Not on the FR3: the Cartesian speed points (speed_points: the KUKA's 0.5 m/s HRC stop) and the singularity rows
(sing_rows: the iisy's shoulder / joint_5 wrist). Both must stay 0 / false in mpc.yaml.
"""

import numpy as np
import pinocchio as pin

from franka_experiments.utils.human_utils import define_control_points
from franka_experiments.utils.kinematics import (
    CBFKinematics, generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids, resolve_frame_id)

FLANGE_FRAME = 'fr3_link8'


class MpcRobot:
    """cfg: MPCSettings; ee_frame: the TCP frame; robot_cfg: fr3_complete.yaml (robot / distance sections);
    control_cfg: fr3_control.yaml (params.self_collision_exclude_pairs); param(name): the node's parameters
    (sc_horizon)."""

    def __init__(self, cfg, ee_frame, robot_cfg, control_cfg, param):
        self.cfg = cfg
        if cfg.speed_points:
            raise ValueError('speed_points must be 0 on the FR3 (the speed rows are the KUKA HRC limit)')
        if cfg.sing_rows:
            raise ValueError('sing_rows must be false on the FR3 (the rows are the iisy shoulder / wrist)')
        self.model, _ = load_pinocchio_model(generate_urdf_from_xacro())
        self.kin = CBFKinematics(self.model)
        self.ee_frame_id = resolve_frame_id(self.model, ee_frame)
        self.flange_id = resolve_frame_id(self.model, FLANGE_FRAME)
        arm_joints = [self.model.joints[j] for j in resolve_arm_joint_ids(self.model)]
        self.arm_q_idx = [joint.idx_q for joint in arm_joints]
        self.arm_v_idx = [joint.idx_v for joint in arm_joints]
        self.q_full = pin.neutral(self.model)      # fingers stay at their neutral position
        self.sing = None                           # no singularity rows on the FR3
        self.sing_window = []
        self.robot_cfg, self.distance_cfg = robot_cfg['robot'], robot_cfg['distance']
        self.link_frame_ids = {frame.name: self.model.getFrameId(frame.name)
                               for frame in self.model.frames if frame.name.startswith('fr3_link')}
        self._points_data, self._points_q = self.model.createData(), pin.neutral(self.model)   # control_points_at
        # Self-collision: the CBF's capsules and pairs, each capsule placed on its link of this model through the
        # fixed offset of its *_sc frame
        self.sc_caps, self.sc_pairs = [], []
        self.sc_horizon = float(param('sc_horizon'))
        if cfg.sc_rows > 0:
            self.sc_caps, self.sc_pairs = self.self_collision_geometry(control_cfg)
        self.fast_data = self.model.createData()   # the fast ticks' own Pinocchio data (tcp_targets)
        self.fast_q_full = self.q_full.copy()

    def kinematics(self, q):
        """At the arm configuration q: (p_tcp, R_tcp, J_tcp 6x7, control points, None (no speed points), workspace
        points: the flange and the TCP, (positions (2, 3), Jacobians (2, 3, 7)) with workspace_rows, else None,
        self-collision rows (a, gap) with sc_rows, else None).

        J_tcp is LOCAL_WORLD_ALIGNED (rows v then ω, in base axes), as the commander's.
        Each control point has 'position', 'radius', 'name' and its 3x7 'jacobian' (rigid on its source_capsule
        link).
        """
        data = self.kin.data
        self.q_full[self.arm_q_idx] = q
        self.kin.update(self.q_full, np.zeros(self.model.nv), with_jdot=False)
        tcp = data.oMf[self.ee_frame_id]
        # Each frame's 6×7 Jacobian once per configuration, the point Jacobians from it:
        # J_p = J_v − [p − o]×·J_ω = J_v + J_ω × (p − o), column by column
        frame_J = {}

        def frame_jacobian(fid):
            J = frame_J.get(fid)
            if J is None:
                J = frame_J[fid] = pin.getFrameJacobian(self.model, data, fid,
                                                        pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:, self.arm_v_idx]
            return J

        def point_jacobians(fids, points):
            """Position Jacobians of many points, each rigid on its frame (stacked elementwise operations)."""
            J = np.stack([frame_jacobian(fid) for fid in fids])
            r = np.asarray(points, dtype=float) - np.array([data.oMf[fid].translation for fid in fids])
            x, y, z = r[:, 0:1], r[:, 1:2], r[:, 2:3]
            Jp = J[:, :3].copy()
            Jp[:, 0] += J[:, 4] * z - J[:, 5] * y
            Jp[:, 1] += J[:, 5] * x - J[:, 3] * z
            Jp[:, 2] += J[:, 3] * y - J[:, 4] * x
            return Jp

        def point_jacobian(fid, p):
            return point_jacobians([fid], [p])[0]

        J_tcp = frame_jacobian(self.ee_frame_id)
        transforms = {name: (data.oMf[fid].rotation.copy(), data.oMf[fid].translation.copy())
                      for name, fid in self.link_frame_ids.items()}
        control_points = define_control_points(transforms, self.robot_cfg, self.distance_cfg)
        if control_points:
            jacobians = point_jacobians([self.link_frame_ids[cp['source_capsule']] for cp in control_points],
                                        [cp['position'] for cp in control_points])
            for cp, Jp in zip(control_points, jacobians):
                cp['jacobian'] = Jp
        workspace = None
        if self.cfg.workspace_rows:
            positions = [data.oMf[self.flange_id].translation.copy(), tcp.translation.copy()]
            workspace = (np.array(positions), point_jacobians([self.flange_id, self.ee_frame_id], positions))
        self_collision = self.self_collision_rows(point_jacobian) if self.cfg.sc_rows > 0 else None
        return tcp.translation.copy(), tcp.rotation.copy(), J_tcp, control_points, None, workspace, self_collision

    def control_points_at(self, q):
        """(positions (P, 3), radii (P,)) of the control points at q, as kinematics() gives them, without the
        Jacobians and on data of their own (the linearisation's left untouched)."""
        self._points_q[self.arm_q_idx] = q
        pin.framesForwardKinematics(self.model, self._points_data, self._points_q)
        transforms = {name: (self._points_data.oMf[fid].rotation, self._points_data.oMf[fid].translation)
                      for name, fid in self.link_frame_ids.items()}
        points = define_control_points(transforms, self.robot_cfg, self.distance_cfg)
        return np.array([cp['position'] for cp in points]), np.array([cp['radius'] for cp in points])

    def self_collision_geometry(self, control_cfg):
        """([(frame id here, p1, p2 in that link's frame, radius)], [(i, j) pairs]): the *_sc capsules of
        franka_description with zero safety distance (the clearance is sc_margin), moved from their *_sc frames
        onto their links."""
        from franka_experiments.utils.kinematics import build_urdf_with_sc
        from franka_experiments.utils.self_collision import build_capsule_pairs, parse_sc_capsules
        path = build_urdf_with_sc(hand=True, safety_distance=0.0)
        with open(path) as fh:
            xml = fh.read()
        capsules = parse_sc_capsules(xml)
        pairs = build_capsule_pairs(capsules, list(control_cfg['params'].get('self_collision_exclude_pairs', [])))
        sc_model = pin.buildModelFromXML(xml)
        sc_data = sc_model.createData()
        pin.framesForwardKinematics(sc_model, sc_data, pin.neutral(sc_model))
        caps = []
        for c in capsules:
            body = sc_data.oMf[sc_model.getFrameId(c.body)]
            offset = body.inverse() * sc_data.oMf[sc_model.getFrameId(c.frame)]
            caps.append((resolve_frame_id(self.model, c.body), offset.act(np.asarray(c.p1, float)),
                         offset.act(np.asarray(c.p2, float)), float(c.radius)))
        return caps, pairs

    def self_collision_rows(self, point_jacobian=None):
        """(a (m, 7), gap (m,)) at the configuration kinematics() last set: the sc_rows closest capsule pairs
        within sc_horizon, a = n̂ᵀ(J_a(p_a) − J_b(p_b)), n̂ from b's closest point to a's (one vectorised
        segment-segment pass). point_jacobian(fid, p): kinematics()' cached one, else kin.point_jacobian_pos."""
        from franka_experiments.utils.self_collision import segment_segment_closest_batch
        if point_jacobian is None:
            point_jacobian = lambda fid, p: self.kin.point_jacobian_pos(fid, p)[:, self.arm_v_idx]  # noqa: E731
        data = self.kin.data
        if not self.sc_pairs:
            return np.zeros((0, len(self.arm_v_idx))), np.zeros(0)
        if not hasattr(self, '_sc_index'):
            self._sc_index = (np.array([i for i, _ in self.sc_pairs]), np.array([j for _, j in self.sc_pairs]),
                              np.array([c[3] for c in self.sc_caps]))
        I, J, radii = self._sc_index
        ends = np.array([(data.oMf[fid].act(p1), data.oMf[fid].act(p2)) for fid, p1, p2, _ in self.sc_caps])
        pa, pb, dist = segment_segment_closest_batch(ends[I, 0], ends[I, 1], ends[J, 0], ends[J, 1])
        gap = dist - radii[I] - radii[J]
        keep = np.where((gap < self.sc_horizon) & (dist > 1e-9))[0]
        keep = keep[np.argsort(gap[keep], kind='stable')][:self.cfg.sc_rows]
        a = [((pa[m] - pb[m]) / dist[m]) @ (point_jacobian(self.sc_caps[I[m]][0], pa[m])
                                              - point_jacobian(self.sc_caps[J[m]][0], pb[m])) for m in keep]
        return np.array(a).reshape(-1, len(self.arm_v_idx)), gap[keep]

    def tcp_position(self, q, fast=False):
        """TCP position only (forward kinematics, no Jacobians). fast: on the fast ticks' own Pinocchio data."""
        q_full, data = (self.fast_q_full, self.fast_data) if fast else (self.q_full, self.kin.data)
        q_full[self.arm_q_idx] = q
        pin.framesForwardKinematics(self.model, data, q_full)
        return data.oMf[self.ee_frame_id].translation.copy()
