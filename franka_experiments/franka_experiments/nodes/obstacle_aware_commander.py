#!/usr/bin/env python3
"""pentagon_qddot_commander with an obstacle-aware reference (R7, 2026-12-14, opt-in).

Everything is inherited (path, task-space law, topics, node name) except the phase law: the reference stops before an
occupied stretch of the path, resumes from the same point when it is free, and moves forward to the first free point
when the obstacle stays. States, rules and the clearance model: ``utils/reference_phase.py``. Selected with
``pentagon_reference:=obstacle_aware`` (torque_control_stack / gz_cbf_stack); the shipped commander is unchanged.

Extra subscription: ``/cbf/per_link_distances`` (MultiLinkDistance). If it never arrives, the node behaves as the
shipped commander and says so. Extra publication, every tick once running, ``/NS_1/reference_state`` (Float64MultiArray):
[t, state (0 RUN, 1 WAIT, 2 SKIP), s, s_dot, hand error m, clearance ahead m, hand gap m, n_wait, n_skip, n_resume].
"""

from __future__ import annotations

from dataclasses import fields

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander
from franka_experiments.utils.config import load_package_yaml
from franka_experiments.utils.node_runtime import run_node_main
from franka_experiments.utils.reference_phase import (
    ObstacleAwarePhase, ObstacleSet, RefPhaseConfig, entries_from_links,
)

#: RefPhaseConfig fields exposed as ROS parameters ``ref_<field>`` (d_safe comes from fr3_control.yaml).
REF_FIELDS = tuple(f.name for f in fields(RefPhaseConfig) if f.name != 'd_safe')
#: real_time_distance publishes BEST_EFFORT: a RELIABLE subscription receives nothing at all (F-8-167).
DISTANCES_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
#: Links rigid with the end effector: their control points translate with the reference.
HAND_LINKS = ('fr3_link7', 'fr3_link8', 'fr3_hand', 'fr3_hand_tcp')


class ObstacleAwareCommander(PentagonQddotCommander):

    def __init__(self):
        self._phase = None
        self._ref_pub = None
        super().__init__()
        if self.gov_on or self._gov_phase is not None:
            raise ValueError('pentagon_reference=obstacle_aware replaces the phase governor: '
                             'governor_enabled must be false and governor_feedforward original')
        if self.timing_law_name != 'linear':
            raise ValueError("pentagon_reference=obstacle_aware needs timing_law 'linear'")
        default = RefPhaseConfig()
        for name in REF_FIELDS:
            self.declare_parameter(f'ref_{name}', getattr(default, name))
        self.declare_parameter('ref_distances_topic', '/cbf/per_link_distances')
        self.declare_parameter('ref_state_topic', '/NS_1/reference_state')
        ctl = load_package_yaml('franka_experiments', 'config/fr3_control.yaml')
        self._ref_cfg = RefPhaseConfig(
            d_safe=float(ctl['params']['d_safe']),
            **{n: type(getattr(default, n))(self.get_parameter(f'ref_{n}').value) for n in REF_FIELDS})
        self._obstacles = ObstacleSet(self._ref_cfg.memory_s)
        self._ref_warned = False

        from franka_msgs.msg import MultiLinkDistance
        topic = str(self.get_parameter('ref_distances_topic').value)
        self._dist_sub = self.create_subscription(MultiLinkDistance, topic, self._dist_cb, DISTANCES_QOS)
        self._ref_pub = self.create_publisher(
            Float64MultiArray, str(self.get_parameter('ref_state_topic').value), 10)
        self._ref_msg = Float64MultiArray()
        self.get_logger().warn(f'EXPERIMENT obstacle-aware reference (R7) on {topic}: {self._ref_cfg}')

    # ── inputs of the phase law ─────────────────────────────────────────────
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _dist_cb(self, msg) -> None:
        """Runs on the same single-threaded executor as _tick: no lock needed."""
        if self._phase is None:
            return                                     # no EE position yet: the offsets would be garbage
        on_path = self._phase.err < self._ref_cfg.rejoin_tol
        self._obstacles.update(self._now_s(), *entries_from_links(
            msg.links, self._p_ee, HAND_LINKS, self._ref_cfg.min_obstacle_z), on_path=on_path)

    def _path_points(self, s_arr: np.ndarray) -> np.ndarray:
        """P(s) for an array of phases. position() returns a view of a cached buffer, hence the copies."""
        return np.array([self._path.position(float(s)).copy() for s in s_arr])

    # ── the one overridden piece of the commander ───────────────────────────
    def _build_timing_law(self):
        self._phase = ObstacleAwarePhase(
            1.0 / self.cycle_time, self.approach_time, self._ref_cfg, self._obstacles,
            path=self._path_points, hand=lambda: self._p_ee, clock=self._now_s,
            log=lambda m: self.get_logger().info(m))
        return self._phase

    def _tick(self):
        super()._tick()
        ph = self._phase
        if ph is None or not self._running or self._ref_pub is None:
            return
        if self._obstacles.t_last is None and not self._ref_warned and ph.s > self._approach_span + 1.0:
            self._ref_warned = True
            self.get_logger().error('obstacle-aware reference: no distance message received in the first cycle; '
                                    'the reference is running on time alone')
        c = ph.counts
        self._ref_msg.data = [self._now_s(), float(ph.state), float(ph.s), float(ph._s_dot), ph.err, ph.c_ahead,
                              self._obstacles.hand_gap, float(c['wait']), float(c['skip']), float(c['resume'])]
        self._ref_pub.publish(self._ref_msg)


def main(args=None):
    run_node_main(ObstacleAwareCommander, args=args)


if __name__ == '__main__':
    main()
