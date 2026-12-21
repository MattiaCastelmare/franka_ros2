#!/usr/bin/env python3
"""pentagon_qddot_commander whose path goes AROUND the obstacles (R9, 2026-12-14, opt-in).

Everything is inherited (task-space law, topics, node name) except two things set when the trajectory starts: the path
is wrapped by ``DeformedPath`` and the phase law is ``PacedPhase``. The reference always moves forward along the
circle; near an obstacle the circle is displaced, only there and only as much as needed. Rules and limits:
``utils/path_deform.py``. Selected with ``pentagon_reference:=deformed``; the shipped commander is unchanged.

Extra subscription: ``/cbf/per_link_distances`` (if it never arrives the node behaves as the shipped commander and says
so). Extra publication, every tick once running, ``/NS_1/reference_state`` (Float64MultiArray, same first fields as R7):
[t, state (0 RUN, 1 WAIT, 3 DETOUR), s, s_dot, hand error m, detour at s m, hand gap m, n_wait, n_switch, pace,
 e_still(3), P(s)(3) undeformed, e_moving(3)].
"""

from __future__ import annotations

from dataclasses import fields

import numpy as np
import pinocchio as pin
from std_msgs.msg import Float64MultiArray

from franka_experiments.nodes.obstacle_aware_commander import DISTANCES_QOS, HAND_LINKS
from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander
from franka_experiments.utils.config import load_package_yaml
from franka_experiments.utils.node_runtime import run_node_main
from franka_experiments.utils.path_deform import (
    ArmProxy, DeformConfig, DeformedPath, ObstacleStore, PacedPhase, PathDeformer,
)
from franka_experiments.utils.reference_phase import entries_from_links

#: DeformConfig fields exposed as ROS parameters ``def_<field>`` (d_safe comes from fr3_control.yaml).
DEF_FIELDS = tuple(f.name for f in fields(DeformConfig) if f.name != 'd_safe')


def arm_proxy(model: pin.Model, q: np.ndarray, p_tcp: np.ndarray) -> ArmProxy:
    """The forearm proxy at the start configuration (the hand orientation is held from here on)."""
    data = model.createData()

    def points(x):
        pin.framesForwardKinematics(model, data, x)
        return [data.oMf[model.getFrameId(n)].translation.copy() for n in ('fr3_link2', 'fr3_link4', 'fr3_link6')]
    shoulder, elbow, wrist = points(q)
    folded = np.array(q, dtype=float)
    j = model.joints[model.getJointId('fr3_joint4')].idx_q
    folded[j] = model.lowerPositionLimit[j] + 0.1
    s, _, w = points(folded)
    return ArmProxy(shoulder, elbow, wrist, p_tcp, d_min=float(np.linalg.norm(w - s)))


class PathDeformCommander(PentagonQddotCommander):

    def __init__(self):
        self._phase = None
        self._ref_pub = None
        super().__init__()
        if self.gov_on or self._gov_phase is not None:
            raise ValueError('pentagon_reference=deformed replaces the phase governor: '
                             'governor_enabled must be false and governor_feedforward original')
        if self.timing_law_name != 'linear':
            raise ValueError("pentagon_reference=deformed needs timing_law 'linear'")
        if self._use_plane_frame:
            raise ValueError('pentagon_reference=deformed needs the path in the base frame (obstacles are in it)')
        default = DeformConfig()
        for name in DEF_FIELDS:
            self.declare_parameter(f'def_{name}', getattr(default, name))
        self.declare_parameter('def_distances_topic', '/cbf/per_link_distances')
        self.declare_parameter('def_state_topic', '/NS_1/reference_state')
        ctl = load_package_yaml('franka_experiments', 'config/fr3_control.yaml')
        self._def_cfg = DeformConfig(
            d_safe=float(ctl['params']['d_safe']),
            **{n: type(getattr(default, n))(self.get_parameter(f'def_{n}').value) for n in DEF_FIELDS})
        self._obstacles = ObstacleStore(self._def_cfg)
        self._ref_warned = False

        from franka_msgs.msg import MultiLinkDistance
        topic = str(self.get_parameter('def_distances_topic').value)
        self._dist_sub = self.create_subscription(MultiLinkDistance, topic, self._dist_cb, DISTANCES_QOS)
        self._ref_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('def_state_topic').value), 10)
        self._ref_msg = Float64MultiArray()
        self.get_logger().warn(f'EXPERIMENT deformed reference path (R9) on {topic}: {self._def_cfg}')

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _dist_cb(self, msg) -> None:
        """Runs on the same single-threaded executor as _tick: no lock needed."""
        if self._phase is None:
            return                                     # no EE position yet: the offsets would be garbage
        o, _, v, off, fr, hand, gap, ids = entries_from_links(
            msg.links, self._p_ee, HAND_LINKS, self._def_cfg.min_obstacle_z, with_tracks=True)
        self._obstacles.update(self._now_s(), o, v, off, fr, ids, hand, gap,
                               on_path=self._phase.err < self._def_cfg.err_lo)

    # ── the one overridden piece of the commander ───────────────────────────
    def _build_timing_law(self):
        """Called by _start_trajectory once the composite path exists: wrap the path, then return its phase law."""
        def log(m):
            self.get_logger().info(m)
        rate = 1.0 / self.cycle_time
        arm = arm_proxy(self.pin_model, self._q_full, self._path.position(0.0).copy())
        deformer = PathDeformer(self._def_cfg, self._obstacles, lambda x: self._cycle_path.position(x).copy(),
                                rate, arm, log)
        self._path = DeformedPath(self._path, self._approach_span, deformer)
        self._phase = PacedPhase(rate, self.approach_time, self._def_cfg, deformer, self._approach_span,
                                 point=lambda s: np.array(self._path.position(s)), hand=lambda: self._p_ee,
                                 clock=self._now_s, log=log)
        return self._phase

    def _tick(self):
        super()._tick()
        ph = self._phase
        if ph is None or not self._running or self._ref_pub is None:
            return
        if self._obstacles.t_last is None and not self._ref_warned and ph.s > self._approach_span + 1.0:
            self._ref_warned = True
            self.get_logger().error('deformed reference: no distance message received in the first cycle; '
                                    'the reference is the plain path')
        e, em = (d.e if d.e is not None else np.zeros(3) for d in (ph.f.still, ph.f.moving))
        self._ref_msg.data = [self._now_s(), float(ph.state), float(ph.s), float(ph._s_dot), ph.err, ph.amp,
                              float(self._obstacles.hand_gap), float(ph.n_wait), float(ph.f.n_switch), ph.sigma,
                              *map(float, e), *map(float, self._path.base.position(ph.s)),
                              *map(float, em)]
        self._ref_pub.publish(self._ref_msg)


def main(args=None):
    run_node_main(PathDeformCommander, args=args)


if __name__ == '__main__':
    main()
