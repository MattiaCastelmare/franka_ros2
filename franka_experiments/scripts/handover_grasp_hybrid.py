#!/usr/bin/env python3
"""Grasp pose node of grasp_method:=hybrid: the RL policy's grasps (handover_grasp_rl.py) first, the geometric method of
grasp_method:=improved (handover_grasp_prior.py: HGGD + analytic candidates, human-like preferences) when none of them passes
the node's checks in that frame.

Why (full simulation 1/11, 11 objects x 5 hand-overs, the same executor): geometric 30/55, RL 27/55, with complementary
objects (RL ahead on box 4 vs 1, can, screwdriver, hammer; geometric on pen 4 vs 0, mouse 3 vs 0, cup 3 vs 1). The policy's
pen grasps were all rejected by the node (palm side): with the fallback those frames still get a geometric grasp.

  run   handover_grasp_hybrid.py pose --ros-args -p policy_path:=<weights> (the improved parameters, config/grasp_improved.yaml)
"""

import os
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

import handover_grasp as HG
import handover_grasp_prior as HP
import handover_grasp_rl as HR


class HybridPoseNode(HR.RLPoseNode):
    def __init__(self):
        # the geometric backend is the improved node's (HGGD wrapped with its analytic candidates): build it, keep it
        HP.PriorPoseNode.__init__(self)
        geometric = self.backend
        self._setup_policy()  # the RL node's policy, evaluator and overshoot compensation
        if geometric is None:
            raise RuntimeError('hybrid grasp node: HGGD not available, use grasp_method:=rl')
        self.geometric = geometric
        self.backend = self.both
        self.source_count = {'rl': 0, 'geometric': 0}
        self.get_logger().info(f'grasp backend: RL policy ({"multimodal" if self.multimodal else "unimodal"}, evaluator '
                               f'{self.gq is not None}), geometric fallback')

    KEYS = ('R', 't', 'width', 'depth', 'height', 'score')

    def both(self, rgb, depth, K, region):
        """One candidate set (the node filters it as a whole before publish), 'src' 1 = policy, 0 = geometric."""
        parts = [(self.rl_grasps(rgb, depth, K, region), 1), (self.geometric(rgb, depth, K, region), 0)]
        parts = [(g, s) for g, s in parts if g is not None and len(g['score'])]
        if not parts:
            return None
        out = {k: np.concatenate([np.asarray(g[k], dtype=np.float64) for g, _ in parts]) for k in self.KEYS}
        out['src'] = np.concatenate([np.full(len(g['score']), s) for g, s in parts])
        return out

    def publish(self, depth_msg, pose, g, *rest):
        before = self.stats['published']
        for src, node in ((1, HR.RLPoseNode), (0, HP.PriorPoseNode)):
            keep = g['src'] == src
            if not keep.any():
                continue
            node.publish(self, depth_msg, pose, {k: g[k][keep] for k in self.KEYS}, *rest)
            if self.stats['published'] > before:
                self.source_count['rl' if src else 'geometric'] += 1
                break
        self.get_logger().info(f'published grasps by source: {self.source_count}', throttle_duration_sec=5.0)


def main(args=None):
    if len(sys.argv) < 2 or sys.argv[1] != 'pose':
        HG.main(args)
        return
    rclpy.init(args=args)
    if os.environ.get('POSE_LOCAL_BETWEEN', '1') == '1':
        HG.between_fingers = HP.between_fingers_local
    node = HybridPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
