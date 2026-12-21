"""R9: wiring of path_deform_commander (needs a sourced ROS 2)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('franka_msgs.msg')
from franka_msgs.msg import LinkDistance, MultiLinkDistance  # noqa: E402

from franka_experiments.nodes import path_deform_commander as M  # noqa: E402
from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander  # noqa: E402
from franka_experiments.utils.path_deform import DeformConfig, ObstacleStore  # noqa: E402


def test_a_real_message_reaches_the_obstacle_store():
    ld = LinkDistance(robot_link_name='fr3_link8', distance=0.2, valid=True, track_id=3, frames_seen=20)
    ld.closest_point_robot.x, ld.closest_point_robot.z = 0.4, 0.5
    ld.closest_point_human.x, ld.closest_point_human.y, ld.closest_point_human.z = 0.4, -0.3, 0.5
    cfg = DeformConfig()
    node = NS(_phase=NS(err=0.0), _def_cfg=cfg, _obstacles=ObstacleStore(cfg), _now_s=lambda: 5.0,
              _p_ee=np.array([0.4, 0.0, 0.5]))
    M.PathDeformCommander._dist_cb(node, MultiLinkDistance(links=[ld]))
    c, R = node._obstacles.spheres(5.0, False)
    o, cam = np.array([0.4, -0.3, 0.5]), node._obstacles.cam
    np.testing.assert_allclose(c, [o + cfg.obstacle_radius * (o - cam) / np.linalg.norm(o - cam)], atol=1e-6)
    assert R[0] == pytest.approx(0.1 + cfg.obstacle_radius, abs=1e-6)
    assert node._obstacles.hand_gap == pytest.approx(0.2, abs=1e-6)


def test_only_the_path_phase_and_the_tick_are_overridden():
    own = {k for k, v in vars(M.PathDeformCommander).items() if callable(v)}
    assert own & set(dir(PentagonQddotCommander)) - set(dir(object)) == {'_build_timing_law', '_tick'}
    assert M.DISTANCES_QOS.reliability.name == 'BEST_EFFORT'                       # F-8-167
