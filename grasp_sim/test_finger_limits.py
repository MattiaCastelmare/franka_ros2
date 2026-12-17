"""Regression for a slip followed by an empty close in the FR3 twin."""
import numpy as np
import pytest


def test_grasp_force_override_is_limited_to_closing(monkeypatch):
    from types import SimpleNamespace
    pytest.importorskip('mujoco')
    pytest.importorskip('rclpy')
    import mujoco_world as world
    import scene

    monkeypatch.delenv('GRASP_SIM_GRIP_DEBUG', raising=False)
    monkeypatch.delenv('GRASP_SIM_GRASP_FORCE_N', raising=False)
    assert world.grasp_force_limit() == scene.GRASP_FORCE_N
    for bad in ('0', '-1', 'nan', 'inf', '41'):
        monkeypatch.setenv('GRASP_SIM_GRASP_FORCE_N', bad)
        with pytest.raises(ValueError):
            world.grasp_force_limit()
    monkeypatch.setenv('GRASP_SIM_GRASP_FORCE_N', '25')
    sim = SimpleNamespace(close=False, grasp_force=world.grasp_force_limit())
    world.World._on_gripper_cmd(sim, SimpleNamespace(data=True))
    assert sim.grip_force == 25. and sim.grip_speed == scene.GRIPPER_SPEED_M_S
    world.World._on_gripper_cmd(sim, SimpleNamespace(data=False))
    assert sim.grip_force == scene.GRASP_FORCE_N


def test_finger_stops_after_slip():
    mj = pytest.importorskip('mujoco')
    pytest.importorskip('rclpy')
    import mujoco_world as world
    import scene

    model = world.build_model()
    data = mj.MjData(model)
    fingers = [model.joint(name).id for name in scene.FINGERS]
    arm = [model.joint(name).id for name in scene.JOINTS]
    q, v = model.jnt_qposadr[fingers], model.jnt_dofadr[fingers]
    # The pads approach the stops at about 1 m/s just after a slip in FR3valid244.
    data.qpos[q] = 0.001
    data.qvel[v] = -1.
    widths = []
    for _ in range(round(0.1 / world.DT)):
        data.qpos[model.jnt_qposadr[arm]] = scene.Q_HOME
        data.qvel[model.jnt_dofadr[arm]] = 0.
        data.qfrc_applied[v] = -scene.GRASP_FORCE_N
        mj.mj_step(model, data)
        widths.append(data.qpos[q].sum())
    # Allow for solver compliance, with no clipping of the joint readings.
    assert np.min(widths) > -2.0 * world.DT * 1.0
    assert abs(widths[-1]) < 0.0005


def test_force_peak_preserves_small_contacts_during_and_after_closing(monkeypatch):
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    monkeypatch.setenv('GRASP_SIM_MSGS', 'franka_thales_msgs')
    from grasp_sim import GraspSim
    sim = SimpleNamespace(trial={}, state='GIVE', close=False)
    GraspSim.on_hand_force(sim, SimpleNamespace(data=[0.0007]))
    sim.state, sim.close = 'LETGO', True
    GraspSim.on_hand_force(sim, SimpleNamespace(data=[0.002]))
    GraspSim.on_hand_force(sim, SimpleNamespace(data=[0.]))
    assert sim.trial['hand_force_take_n'] == 0.0007
    assert sim.trial['hand_force_release_n'] == sim.trial['hand_force_max_n'] == 0.002


@pytest.mark.parametrize('state', ['AWAY', 'FINAL_AWAY'])
def test_withdrawal_force_belongs_to_finished_offer(state, monkeypatch, tmp_path):
    import json
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    monkeypatch.setenv('GRASP_SIM_MSGS', 'franka_thales_msgs')
    import grasp_sim as twin
    monkeypatch.setattr(twin, 'AUDIT_WITHDRAWAL', True)
    previous = dict(n=1, success=False, hand_force_max_n=0.)
    sim = SimpleNamespace(trial={}, state=state, close=False, results=[previous],
                          now=lambda: 12., out_dir=tmp_path, get_logger=lambda: SimpleNamespace(info=lambda _: None))
    twin.GraspSim.on_hand_force(sim, SimpleNamespace(data=[0.0007, 11.84]))
    twin.GraspSim.on_hand_force(sim, SimpleNamespace(data=[0., 11.99]))
    twin.GraspSim.write_result(sim)
    row = json.loads((tmp_path / 'trials.jsonl').read_text())
    assert row['withdrawal_verified'] and not row['success']
    assert row['hand_force_max_n'] == row['hand_force_release_n'] == 0.0007
    assert not sim.trial


def test_mask_pixel_selection_preserves_detector_noise(monkeypatch):
    from scipy import ndimage
    pytest.importorskip('rclpy')
    monkeypatch.setenv('GRASP_SIM_MSGS', 'franka_thales_msgs')
    import grasp_sim as twin
    rng = np.random.default_rng(42)
    for shape in ((7, 9), (480, 640)):
        m = np.zeros(shape, dtype=bool)
        m[0:shape[0] // 2, 1:shape[1] // 2] = True
        for mask in (m, ~m, np.ones_like(m), np.zeros_like(m)):
            for outside in (True, False):
                jitter = rng.uniform(0., .3 if outside else 1.5, shape)
                dist = ndimage.distance_transform_edt(mask)
                score = dist * (1. + jitter) if outside else dist + jitter
                idx = np.flatnonzero(mask)
                n = max(1, len(idx) // 7)
                old = idx[np.argsort(score.flat[idx])[:n]]
                new = twin._nearest_pixels(mask, jitter, n, outside)
                np.testing.assert_array_equal(np.sort(old), np.sort(new))


def test_detector_crop_preserves_scores_at_edges_and_with_large_additions(monkeypatch):
    from scipy import ndimage
    pytest.importorskip('rclpy')
    monkeypatch.setenv('GRASP_SIM_MSGS', 'franka_thales_msgs')
    import grasp_sim as twin
    rng = np.random.default_rng(7)
    for row, col in [(0, 0), (55, 80), (107, 145)]:
        region = np.zeros((120, 160), bool)
        region[row:row+13, col:col+15] = True
        for outside, count in [(False, 50), (True, 120), (True, 900), (True, 20000)]:
            mask = ~region if outside else region
            idx = np.flatnonzero(mask)
            noise = rng.uniform(0., .3, mask.shape)
            dist = ndimage.distance_transform_edt(mask)
            score = dist * (1. + noise) if outside else dist + noise
            ref = idx[np.argsort(score.flat[idx])[:count]]
            actual = twin._nearest_pixels(mask, noise, count, outside)
            np.testing.assert_array_equal(np.sort(ref), np.sort(actual))


def test_pad_clearance_includes_both_pads_and_endpoints(monkeypatch):
    pytest.importorskip('rclpy')
    monkeypatch.setenv('GRASP_SIM_MSGS', 'franka_thales_msgs')
    import grasp_sim as twin
    pads = np.array([[[0., y, 0.], [0., y, .045]] for y in (-.04, .04)])
    # Parallel, crossing and closest at the tip, in the translated hand frame.
    bones = [([0., .04, 0.], [0., .04, .05], .01),
             ([-.08, .04, .02], [.08, .04, .02], .012),
             ([-.1, -.04, .055], [-.1, -.04, .065], .011)]
    def gap(bs):
        return twin.pad_clearance(pads, bs, [.1, 0., 0.], np.eye(3))
    np.testing.assert_allclose([gap(bones[:1]), gap(bones[:2]), gap(bones)], [.08, -.002, -.011], atol=1e-12)


def test_compact_camera_keeps_subscribed_frames_and_identical_depth(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock
    pytest.importorskip('rclpy')
    import mujoco_world as world
    import scene

    w, h, _ = scene.camera_info('main')
    depth = np.linspace(.1, 7., w * h, dtype=np.float32).reshape(h, w)
    noise = scene.DepthNoise('main', np.random.default_rng(42))
    rng = np.random.default_rng(42)
    normal = rng.standard_normal(2 * w * h, dtype=np.float32)
    for compact, listeners in [(False, 0), (True, 0), (True, 1)]:
        monkeypatch.setattr(world, 'COMPACT', compact)
        pubs = {name: Mock() for name in ('rgb', 'depth', 'info', 'dinfo')}
        pubs['rgb'].get_subscription_count.return_value = listeners
        cam = Mock()
        colour = not compact or listeners > 0
        cam.render.side_effect = ([np.zeros((h, w, 3), np.uint8)] if colour else []) + [depth]
        sim = SimpleNamespace(d=SimpleNamespace(time=1.), cam_pubs={'main': pubs}, noise={'main': noise})
        world.World.publish_cameras(sim, {'main': cam}, ['main'])
        assert pubs['rgb'].publish.call_count == int(colour)
        assert cam.update_scene.call_count == (1 if compact else 2)
        for channel in ('info', 'dinfo', 'depth'):
            pubs[channel].publish.assert_called_once()
        start = int(rng.integers(0, normal.size - depth.size))
        noisy = depth + normal[start:start + depth.size].reshape(depth.shape) * (noise.sigma * depth ** 2)
        expected = np.where((depth > noise.lo) & (depth < noise.hi), noisy, 0.)
        expected = np.clip(np.round(expected * 1000.), 0, 65535).astype(np.uint16)
        assert pubs['depth'].publish.call_args.args[0].data.tobytes() == expected.tobytes()


@pytest.mark.parametrize('name', ['main', 'd405'])
def test_fused_depth_identical_pixels_and_rng(name, monkeypatch):
    pytest.importorskip('rclpy')
    numba = pytest.importorskip('numba')
    import mujoco_world as world
    import scene

    ref = scene.DepthNoise(name, np.random.default_rng(42))
    fast = scene.DepthNoise(name, np.random.default_rng(42))
    monkeypatch.setattr(world, '_compiled_depth', numba.njit(world._depth_kernel))
    w, h, _ = scene.camera_info(name)
    rng = np.random.default_rng(1)
    for _ in range(4):
        frame = rng.uniform(0, ref.hi + .1, (h, w)).astype(np.float32)
        frame[0, :4] = ref.lo, ref.hi, np.nextafter(np.float32(ref.lo), np.float32(10)), np.nan
        expected = np.clip(np.rint(ref(frame) * 1000.), 0, 65535).astype(np.uint16)
        actual = world.depth_mm(frame, fast)
        assert world.image_bytes(actual).tobytes() == expected.tobytes()
        assert fast.rng.bit_generator.state == ref.rng.bit_generator.state
