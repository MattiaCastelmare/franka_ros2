"""R7: the wiring of obstacle_aware_commander that the pure phase-law tests cannot see (needs a sourced ROS 2)."""
import inspect
from types import SimpleNamespace as NS

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('franka_msgs.msg')
from franka_msgs.msg import LinkDistance, MultiLinkDistance  # noqa: E402
from rclpy.qos import QoSCompatibility, QoSProfile, ReliabilityPolicy, qos_check_compatible  # noqa: E402

from franka_experiments.nodes import obstacle_aware_commander as M  # noqa: E402
from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander  # noqa: E402
from franka_experiments.utils.reference_phase import ObstacleSet, RefPhaseConfig  # noqa: E402


def test_subscription_is_compatible_with_the_perception_publisher():
    """F-8-167: a RELIABLE subscription received nothing and cell R01 ran as the shipped commander."""
    pub = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)      # real_time_distance._be_qos
    # (durability is SYSTEM_DEFAULT on both sides, so the best verdict is a WARNING, not OK)
    assert qos_check_compatible(pub, M.DISTANCES_QOS)[0] != QoSCompatibility.ERROR
    assert qos_check_compatible(pub, QoSProfile(depth=1))[0] == QoSCompatibility.ERROR     # the bug
    assert 'self._dist_cb, DISTANCES_QOS' in inspect.getsource(M.ObstacleAwareCommander.__init__)


def test_a_real_message_reaches_the_obstacle_set():
    ld = LinkDistance(robot_link_name='fr3_link8', distance=0.2, valid=True, track_id=3, frames_seen=20)
    ld.closest_point_robot.x, ld.closest_point_robot.z = 0.4, 0.5
    ld.closest_point_human.x, ld.closest_point_human.y, ld.closest_point_human.z = 0.4, -0.3, 0.5
    ld.obstacle_velocity.y = 0.3
    cfg = RefPhaseConfig()
    node = NS(_phase=NS(err=0.0), _ref_cfg=cfg, _obstacles=ObstacleSet(cfg.memory_s), _now_s=lambda: 5.0,
              _p_ee=np.array([0.4, 0.0, 0.5]))
    M.ObstacleAwareCommander._dist_cb(node, MultiLinkDistance(links=[ld]))
    c, v, off, tracked = node._obstacles.centres(5.0, cfg.obstacle_radius, cfg.min_frames)
    np.testing.assert_allclose(c, [[0.4, -0.35, 0.5]], atol=1e-6)
    np.testing.assert_allclose(v, [[0.0, 0.3, 0.0]], atol=1e-6)
    assert tracked.all() and off[0] == pytest.approx(0.1, abs=1e-6)
    assert node._obstacles.hand_gap == pytest.approx(0.2, abs=1e-6)
    np.testing.assert_allclose(node._obstacles.hand_offsets, [[0.0, 0.0, 0.0]], atol=1e-6)


def test_only_the_phase_law_and_the_tick_are_overridden():
    own = {k for k, v in vars(M.ObstacleAwareCommander).items() if callable(v)}
    assert own & set(dir(PentagonQddotCommander)) - set(dir(object)) == {'_build_timing_law', '_tick'}
