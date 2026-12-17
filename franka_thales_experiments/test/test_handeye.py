import numpy as np
from scipy.spatial.transform import Rotation

from franka_thales_experiments.utils import handeye as he


def _pose(rng, t_scale=0.3, r_scale=0.6):
    return he.to_matrix(rng.normal(size=3) * r_scale, rng.normal(size=3) * t_scale)


def _dataset(n=25, noise_m=0.0, noise_deg=0.0, seed=0):
    rng = np.random.default_rng(seed)
    X = he.to_matrix([2.0, -0.4, 0.3], [1.5, 0.1, 1.0])     # base → camera
    Y = he.to_matrix([0.1, 0.2, -0.3], [0.02, -0.01, 0.06])  # flangia → tag
    A, B = [], []
    for _ in range(n):
        Ai = _pose(rng)
        Bi = he.invert(X) @ Ai @ Y
        noise = he.to_matrix(np.radians(noise_deg) * rng.normal(size=3), noise_m * rng.normal(size=3))
        A.append(Ai)
        B.append(Bi @ noise)
    return X, Y, A, B


def _err(T1, T2):
    E = he.invert(T1) @ T2
    return np.linalg.norm(E[:3, 3]) * 1000, he.rotation_deg(E[:3, :3])


def test_exact_data_recovers_x_and_y():
    X, Y, A, B = _dataset()
    out = he.solve(A, B)
    assert _err(out["X"], X)[0] < 1e-3 and _err(out["X"], X)[1] < 1e-4
    assert _err(out["Y"], Y)[0] < 1e-3
    assert out["acceptable"]


def test_noisy_data_within_millimetres():
    X, Y, A, B = _dataset(noise_m=0.002, noise_deg=0.3, seed=1)
    out = he.solve(A, B)
    t_mm, r_deg = _err(out["X"], X)
    assert t_mm < 5.0 and r_deg < 0.5
    assert out["acceptable"]


def test_outlier_is_rejected():
    X, Y, A, B = _dataset(n=20, noise_m=0.001, seed=2)
    B[7] = B[7] @ he.to_matrix([0.0, 0.0, 0.5], [0.15, 0.0, 0.0])   # rilevamento sbagliato
    out = he.solve(A, B)
    assert 7 not in out["kept"]
    assert _err(out["X"], X)[0] < 3.0


def test_bad_data_is_not_acceptable():
    rng = np.random.default_rng(3)
    A = [_pose(rng) for _ in range(15)]
    B = [_pose(rng) for _ in range(15)]                # no relation with A
    assert not he.solve(A, B)["acceptable"]


def test_transform_dict_round_trip():
    T = he.to_matrix([0.3, -0.2, 1.0], [1.0, 2.0, 3.0])
    d = he.transform_dict(T, "base_link", "camera_color_optical_frame")
    q = [d["rotation"][k] for k in "xyzw"]
    R = Rotation.from_quat(q).as_matrix()
    assert np.allclose(R, T[:3, :3], atol=1e-5)
    assert d["translation"] == {"x": 1.0, "y": 2.0, "z": 3.0}


def test_noisy_tag_rotation_does_not_spoil_the_camera():
    """The iisy case: a noisy tag rotation (5°), a good centre (2 mm lateral, 8 mm in
    depth). The camera must still come within a few millimetres."""
    rng = np.random.default_rng(4)
    X = he.to_matrix([2.0, -0.4, 0.3], [1.5, 0.1, 1.0])
    Y = he.to_matrix([0.1, 0.2, -0.3], [0.07, -0.01, 0.05])
    A, B = [], []
    for _ in range(25):
        Ai = _pose(rng)
        Bi = he.invert(X) @ Ai @ Y
        Bi[:3, :3] = Bi[:3, :3] @ Rotation.from_rotvec(np.radians(5) * rng.normal(size=3)).as_matrix()
        Bi[:3, 3] += np.array([0.002, 0.002, 0.008]) * rng.normal(size=3)
        A.append(Ai)
        B.append(Bi)
    out = he.solve(A, B)
    t_mm, r_deg = _err(out["X"], X)
    assert t_mm < 6.0 and r_deg < 0.5, (t_mm, r_deg)
    assert out["acceptable"]


# ── FR3 (11/12/2026): what differs from the KUKA ──────────────────────────────

def _fr3_launch(name):
    import importlib.util
    import os
    path = os.path.join(os.path.dirname(__file__), "..", "launch", name)
    spec = importlib.util.spec_from_file_location(name.split(".")[0], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _default(module, name):
    from launch.actions import DeclareLaunchArgument
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.name == name:
            return "".join(s.text for s in entity.default_value)
    raise AssertionError(f"no launch argument {name}")


def test_fr3_one_range_per_joint():
    import yaml
    from franka_thales_experiments.nodes.handeye_calibration import JOINTS
    assert len(JOINTS) == 7
    assert len(yaml.safe_load(_default(_fr3_launch("handeye_calibration.launch.py"), "joint_ranges"))) == 7


def test_fr3_trajectory_controller_on_the_seven_joints():
    import yaml
    cfg = yaml.safe_load(_fr3_launch("fr3_robot.launch.py").trajectory_controllers_yaml("fr3", False))["/**"]
    jtc = cfg["joint_trajectory_controller"]["ros__parameters"]
    assert jtc["command_interfaces"] == ["effort"]
    assert jtc["joints"] == [f"fr3_joint{i}" for i in range(1, 8)] == list(jtc["gains"])
    assert cfg["controller_manager"]["ros__parameters"]["update_rate"] == 1000


def test_fr3_low_paths_are_refused():
    """The hand reaches 21 cm below the flange: a path that dips under min_flange_z_m is refused, also between two high poses."""
    from franka_thales_experiments.nodes.handeye_calibration import HandEyeCalibration, JOINTS
    from franka_thales_experiments.utils.robot_description import urdf_xml
    from franka_thales_experiments.utils.urdf_chain import KinematicChain

    class Stub:
        chain = KinematicChain.from_urdf(urdf_xml(), "base", "fr3_link8")
        par = {"min_flange_z_m": 0.30}
        _q_chain, _fk = HandEyeCalibration._q_chain, HandEyeCalibration._fk
        path_is_high = HandEyeCalibration.path_is_high

    home = np.array([0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4])
    assert len(home) == len(JOINTS)
    s = Stub()
    assert s.path_is_high(home, home + 0.1)
    low = home.copy()
    low[1] += 1.0                                  # shoulder forward: the flange goes down
    assert s._fk(low)[2, 3] < 0.30
    assert not s.path_is_high(home, low)


def test_fr3_only_spawns_the_hand_adapter_with_real_gripper_actions():
    from launch import LaunchContext
    module = _fr3_launch('fr3_robot.launch.py')
    ctx = LaunchContext()
    ctx.launch_configurations.update(arm_id='fr3', robot_ip='127.0.0.1', namespace='NS_1',
                                     controller='velocity', control_delay_s='4')
    for fake, gripper, count in [('true', 'true', 1), ('false', 'false', 1), ('false', 'true', 2)]:
        ctx.launch_configurations.update(use_fake_hardware=fake, load_gripper=gripper)
        assert len(module._setup(ctx)[-1].actions) == count
