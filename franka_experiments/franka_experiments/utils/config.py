"""Reading ``franka_experiments`` configuration off disk.

OWNS
----
Every path-resolution and YAML-parsing helper the package uses to turn a file
into a plain Python ``dict`` / array:

* :func:`load_package_config`  — ``config/fr3_<name>.yaml`` from the package share
* :func:`load_config_file`     — any YAML file, by absolute path
* :func:`load_launch_defaults` — ``config/launch_defaults.yaml``
* :func:`resolve_log_dir`      — where a run's logs are written
* :func:`load_franka_config_defaults` — ``franka_bringup/config/franka.config.yaml``
* :func:`load_extrinsics`      — camera extrinsic calibration → (R, t)
* :func:`load_camera_info_yaml` — ``sensor_msgs/CameraInfo`` dumps (multi-document)

DOES NOT OWN
------------
* Turning a config value into a validated ROS parameter — that is ``utils.params``.
* Declaring launch arguments or generating controller YAML — that is ``utils.ros``.
* Any interpretation of what the loaded values *mean*; callers own that.

Naming note: the package historically had **two** different functions called
``load_robot_config`` — one taking a config *name* and resolving it against the
package share (``utils.cbf_utils``), one taking an absolute *path*
(``utils.distance_utils``).  Same name, different contract.  They are
disambiguated here as :func:`load_package_config` and :func:`load_config_file`.
Both original names remain importable from their original modules, unchanged, so
no existing call site is affected.

Hot-path note: nothing here is called from a timer or subscription callback.
Every function does blocking file I/O and belongs in ``__init__`` only.
"""

from __future__ import annotations

import os
from typing import Any, Dict, Optional, Tuple

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory


def resolve_log_dir(fallback: str = 'ros2_experiments') -> str:
    """Default directory a node writes its run logs into.

    Resolution order, first hit wins:

    1. ``$FRANKA_LOGS_DIR`` — the escape hatch, for a run whose logs belong
       somewhere specific (a bag directory, a USB stick, a CI artifact path).
    2. ``<package source>/franka_logs`` — the repo's own log directory. This is
       the one that matters in the normal setup: the container mounts the repo
       at ``/ros2_ws/src``, so a file written here is visible **on the host**
       immediately, with no ``docker cp``. ``$HOME`` inside the container is not
       mounted, so the old default put every run somewhere the operator could
       not reach from their own file manager. It is also already in
       ``.gitignore``, so runs do not pollute ``git status``.
    3. ``~/<fallback>`` — when the source tree is not there (an installed-only
       deployment, or a copy install), which is the pre-existing behaviour.

    The source tree is identified by ``package.xml`` sitting next to the
    candidate, not by the path shape: under a COPY install this module lives in
    ``site-packages`` and the relative walk would otherwise invent a directory
    three levels up from nowhere.

    Never raises: an unwritable candidate falls through to the next one, because
    a logger that refuses to start is a logger that was not there when it
    mattered.
    """
    import pathlib

    candidates = []
    env = os.environ.get('FRANKA_LOGS_DIR', '').strip()
    if env:
        candidates.append(pathlib.Path(env).expanduser())
    pkg_root = pathlib.Path(__file__).resolve().parents[2]
    if (pkg_root / 'package.xml').is_file():
        candidates.append(pkg_root / 'franka_logs')
    candidates.append(pathlib.Path.home() / fallback)

    for cand in candidates:
        try:
            cand.mkdir(parents=True, exist_ok=True)
            probe = cand / '.write_test'
            probe.touch()
            probe.unlink()
            return str(cand)
        except Exception:                              # noqa: BLE001
            continue
    return str(pathlib.Path.home() / fallback)


def load_package_config(name: str) -> dict:
    """Load ``config/fr3_<name>.yaml`` from the ``franka_experiments`` share dir.

    Args:
        name: Config stem, e.g. ``'control'`` for ``config/fr3_control.yaml``.

    Returns:
        The parsed YAML document.

    Raises:
        FileNotFoundError: If the resolved file does not exist.
    """
    pkg_share = get_package_share_directory('franka_experiments')
    filename = os.path.join(pkg_share, 'config', f'fr3_{name}.yaml')
    with open(filename, 'r') as f:
        data = yaml.safe_load(f)
    return data


def load_config_file(path: str) -> dict:
    """Load an arbitrary YAML config file by absolute path.

    Args:
        path: Absolute path to the YAML file.

    Returns:
        The parsed YAML document.

    Raises:
        FileNotFoundError: If *path* does not exist.
    """
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def load_extrinsics(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Load camera extrinsic calibration from a YAML file.

    Args:
        path: Absolute path to a YAML file with ``translation`` (x, y, z) and
            ``rotation`` (x, y, z, w quaternion) sections.

    Returns:
        ``(R, t)`` where ``R`` is the (3, 3) rotation matrix (camera → base) and
        ``t`` the (3,) translation vector (camera → base).
    """
    with open(path, 'r') as f:
        data = yaml.safe_load(f)

    tx = data['translation']['x']
    ty = data['translation']['y']
    tz = data['translation']['z']

    qx = data['rotation']['x']
    qy = data['rotation']['y']
    qz = data['rotation']['z']
    qw = data['rotation']['w']

    R = np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=float)

    return R, np.array([tx, ty, tz], dtype=float)


def load_camera_info_yaml(
    path: str,
    required_keys: Tuple[str, ...] = ("k",),
) -> Optional[Dict[str, Any]]:
    """Load a CameraInfo-style YAML file, handling multi-document streams.

    ``rgb_intrinsics.yaml`` / ``depth_intrinsics.yaml`` are raw dumps of
    ``sensor_msgs/CameraInfo`` and may contain ``---`` separators, which make a
    plain ``yaml.safe_load()`` fail with *"expected a single document"*.

    Args:
        path: Absolute path to the YAML file.
        required_keys: Keys that must be present for a document to be accepted.

    Returns:
        The first YAML document that is a non-empty ``dict`` containing all
        *required_keys*, or ``None`` if no such document is found.
    """
    with open(path, "r") as fh:
        for doc in yaml.safe_load_all(fh):
            if not isinstance(doc, dict):
                continue
            if all(key in doc for key in required_keys):
                return doc
    return None


def load_franka_config_defaults(robot_key: str = 'ROBOT1') -> Tuple[dict, str]:
    """Read ``franka_bringup/config/franka.config.yaml`` and return defaults.

    Args:
        robot_key: Top-level key naming the robot entry, e.g. ``'ROBOT1'``.

    Returns:
        ``(defaults, config_path)`` where *defaults* maps arm_id, robot_ip,
        use_fake_hardware, namespace, fake_sensor_commands and load_gripper to
        **string** values suitable for ``DeclareLaunchArgument``, and
        *config_path* is the file that was read (for logging).

    Note:
        Never raises: on any failure it warns on stdout and returns the
        hard-coded defaults, so launch composition cannot be broken by a missing
        or malformed bringup config.
    """
    defaults = {
        'arm_id': 'fr3',
        'robot_ip': '192.168.2.10',
        'use_fake_hardware': 'false',
        'namespace': '',
        'fake_sensor_commands': 'false',
        'load_gripper': 'false',
    }
    config_path = '<not found>'

    try:
        bringup_share = get_package_share_directory('franka_bringup')
        config_path = os.path.join(
            bringup_share, 'config', 'franka.config.yaml')
        with open(config_path, 'r') as fh:
            config = yaml.safe_load(fh)

        if config and robot_key in config:
            robot = config[robot_key]
            for key in defaults:
                if key in robot:
                    val = robot[key]
                    if isinstance(val, bool):
                        defaults[key] = 'true' if val else 'false'
                    else:
                        defaults[key] = str(val)
    except Exception as exc:                       # noqa: BLE001
        print(f'[load_franka_config_defaults] WARN: could not read '
              f'{config_path}: {exc} — using hard-coded defaults.')

    return defaults, config_path


def load_launch_defaults() -> Tuple[dict, str]:
    """Load ``franka_experiments/config/launch_defaults.yaml``.

    Returns:
        ``(defaults, defaults_path)`` where every key of *defaults* is a
        launch-argument name and every value is already a **string** suitable
        for ``DeclareLaunchArgument(default_value=...)``, and *defaults_path* is
        the file that was loaded (for logging).

    Note:
        Never raises: on any failure it warns on stdout and returns an empty
        dict, so callers fall back to their own hard-coded defaults.
    """
    defaults = {}  # empty → callers fall back to their own hardcoded values
    defaults_path = '<not found>'

    try:
        pkg_share = get_package_share_directory('franka_experiments')
        defaults_path = os.path.join(pkg_share, 'config', 'launch_defaults.yaml')
        with open(defaults_path, 'r') as fh:
            raw = yaml.safe_load(fh) or {}
        # Normalise: bools → 'true'/'false', everything else → str
        for k, v in raw.items():
            if isinstance(v, bool):
                defaults[k] = 'true' if v else 'false'
            else:
                defaults[k] = str(v)
    except Exception as exc:  # noqa: BLE001
        print(f'[load_launch_defaults] WARN: could not read '
              f'{defaults_path}: {exc} — helpers will use hard-coded defaults.')

    return defaults, defaults_path


# TODO[LEGACY]: duplicates load_package_config for the fr3_*.yaml files (same resolved path) | confidence: low | superseded-by: load_package_config (same module) | flagged: 2026-09-01
def load_package_yaml(pkg: str, rel: str) -> dict:
    """Load a YAML file addressed as (package, path relative to its share dir).

    MOVED here from ``nodes/cbf_safety_filter.py`` in Phase 3.

    Args:
        pkg: ROS package name, e.g. ``'franka_experiments'``.
        rel: Path relative to that package's share directory, e.g.
            ``'config/fr3_control.yaml'``.

    Returns:
        The parsed YAML document.

    Note:
        Overlaps :func:`load_package_config` for the ``fr3_*.yaml`` files —
        ``load_package_yaml('franka_experiments', 'config/fr3_control.yaml')``
        and ``load_package_config('control')`` resolve to the same file. Kept
        distinct because the call sites differ; see LEGACY.md.
    """
    with open(os.path.join(get_package_share_directory(pkg), rel)) as f:
        return yaml.safe_load(f)


def load_franka_joint_limits(
    joint_keys=None,
    robot: str = 'fr3',
    package: str = 'franka_description',
) -> dict:
    """Official per-joint limits, straight from ``franka_description``.

    Reads ``robots/<robot>/joint_limits.yaml`` — the file the URDF itself is
    generated from — so the numbers a safety filter enforces are the
    manufacturer's, not a copy that can drift. ``fr3_control.yaml`` still
    carries a ``joint_limits`` block for the other nodes; this bypasses it.

    Returns arrays in ``joint_keys`` order:

    ==============  ===========================================================
    ``q_min``       ``limit.lower``  [rad]
    ``q_max``       ``limit.upper``  [rad]
    ``qdot_max``    ``limit.velocity``  [rad/s]
    ``decel_max``   ``position_based_velocity_limits.deceleration_limit``
                    [rad/s²] — the deceleration authority Franka assumes when
                    it builds its position-based velocity envelope
    ``effort_max``  ``limit.effort``  [N·m]
    ``v_offset``    ``position_based_velocity_limits.velocity_offset`` [rad/s]
    ==============  ===========================================================

    NOTE — there is no acceleration limit to read. ``joint_limits.yaml`` has no
    ``acceleration`` field for the FR3 (nor does franka_fr3_moveit_config), so
    ``decel_max`` is the only official q̈-scale number the robot ships. Used
    symmetrically it is exact in the braking direction (that is literally what
    it means) and conservative in the accelerating one.

    ``v_offset`` is returned for completeness but is NOT used by
    :func:`~franka_experiments.utils.cbf_hard_limits.hard_accel_box`, whose
    braking curve is the pure ``sqrt(2·a·h)`` form without Franka's offset.

    Raises:
        KeyError / FileNotFoundError if the package or a joint is missing —
        deliberately fatal: a safety filter must not silently fall back to
        guessed limits.
    """
    import numpy as _np
    keys = list(joint_keys) if joint_keys is not None else [
        f'joint{i}' for i in range(1, 8)]
    doc = load_package_yaml(package, os.path.join('robots', robot,
                                                  'joint_limits.yaml'))
    missing = [k for k in keys if k not in doc]
    if missing:
        raise KeyError(
            f'{package}/robots/{robot}/joint_limits.yaml has no entry for '
            f'{missing} (found: {sorted(doc)})')

    def _col(path):
        out = []
        for k in keys:
            node = doc[k]
            for part in path:
                node = node[part]
            out.append(float(node))
        return _np.array(out)

    return {
        'joints':     keys,
        'q_min':      _col(('limit', 'lower')),
        'q_max':      _col(('limit', 'upper')),
        'qdot_max':   _col(('limit', 'velocity')),
        'effort_max': _col(('limit', 'effort')),
        'decel_max':  _col(('position_based_velocity_limits',
                            'deceleration_limit')),
        'v_offset':   _col(('position_based_velocity_limits',
                            'velocity_offset')),
    }


# ── CBF safety filter: the whole parameter block, as data ────────────────────
#
# Every knob of ``nodes/cbf_safety_filter`` lives here as ``name: (kind,
# bounds)`` and nowhere else. The VALUES live in
# ``config/fr3_control.yaml`` under ``params:`` and nowhere else either — this
# table carries only the type and the validation range, which are not
# configuration: a launch file must be able to retune a gain, not to widen the
# range a gain is allowed to take.
#
# The pattern this replaces had the default written twice, once in the YAML and
# once in the node, and they had drifted: ``qp_rate_hz`` read 200.0 in the node
# against 100.0 in the YAML, ``d_safe`` 0.2 against 0.15,
# ``joint_limit_row_horizon`` 0.6 against 0.30. The YAML won every time — the
# key exists, so ``p.get`` never reached its default — which made the node-side
# numbers dead code that nonetheless read like the configuration. A missing key
# is now a startup failure naming the key, not a silent fallback.

CBF_PARAM_SPEC = {
    'qp_rate_hz': ('float', dict(positive=True, maximum=1000.0)),
    'cbf_update_rate_hz': ('float', dict(positive=True, maximum=1000.0)),
    'd_safe': ('float', dict(minimum=0.0, maximum=2.0)),
    'cbf_obstacle_horizon': ('float', dict(positive=True, maximum=5.0)),
    'k0_cbf': ('float', dict(minimum=0.0, maximum=10000.0)),
    'k1_cbf': ('float', dict(minimum=0.0, maximum=10000.0)),
    'rho_slack': ('float', dict(positive=True)),
    # Upper bound on the OBSTACLE family's slack variable. 1e6 is the
    # preallocated default and means 'soft, priced by rho_slack'. 0.0 makes
    # every obstacle row HARD: the QP may then be infeasible, which the
    # fallback ladder reports rather than hides. Diagnostic knob; it changes
    # no gain and adds no avoidance mechanism.
    'obstacle_slack_max': ('float', dict(minimum=0.0)),
    # Obstacle slack layout: 'family' (one shared quadratic slack, historical)
    # or 'row_l1' (one linear-priced slack per obstacle row). See fr3_control.yaml.
    'obstacle_slack_mode': ('str', dict(choices=('family', 'row_l1'))),
    'rho_slack_l1': ('float', dict(positive=True)),
    'obstacle_row_slack_eps': ('float', dict(positive=True)),
    'obstacle_row_slack_slots': ('int', dict(minimum=1, maximum=256)),
    'obstacle_row_osqp_eps_rel': ('float', dict(positive=True, maximum=1e-2)),
    'rho_slack_self_collision': ('float', dict(positive=True)),
    'rho_slack_joint_limit': ('float', dict(positive=True)),
    'rho_slack_singularity': ('float', dict(positive=True)),
    'rho_slack_retreat': ('float', dict(positive=True)),
    'rho_slack_link_speed': ('float', dict(positive=True)),
    'qp_solver': ('str', dict(choices=('osqp',))),
    'distance_timeout': ('float', dict(positive=True, maximum=10.0)),
    'nom_timeout': ('float', dict(positive=True, maximum=10.0)),
    # Stage 5 P1 (experiment/cbf-reactivity, opt-in): stamped nominal.
    'nominal_source': ('str', dict(choices=('unstamped', 'stamped'))),
    'nom_max_age_s': ('float', dict(minimum=0.0, maximum=10.0)),
    'nom_future_tol_s': ('float', dict(minimum=0.0, maximum=1.0)),
    'nominal_period_s': ('float', dict(minimum=0.0, maximum=1.0)),
    'nominal_qos_reliability': ('str', dict(choices=('reliable', 'best_effort'))),
    # Stage 5 P2-P4 (experiment/cbf-reactivity, opt-in).
    'cbf_slack_mode': ('str', dict(choices=('family', 'row_quadratic', 'row_l1', 'lexicographic'))),
    'cbf_row_normalize': ('bool', dict()),
    'cbf_row_norm_floor': ('float', dict(positive=True, maximum=1.0)),
    'cbf_row_slack_l1': ('float', dict(positive=True, maximum=1e9)),
    'cbf_lex_delta': ('float', dict(minimum=0.0, maximum=1.0)),
    'slew_priority': ('str', dict(choices=('hard', 'soft'))),
    'slew_soft_rho': ('float', dict(positive=True, maximum=1e9)),
    'torque_rate_rows': ('bool', dict()),
    'torque_rate_max': ('float', dict(positive=True, maximum=1e5)),
    'torque_rate_fraction': ('float', dict(positive=True, maximum=1.0)),
    'velocity_box_mode': ('str', dict(choices=('nominal', 'horizon'))),
    'velocity_box_horizon_s': ('float', dict(positive=True, maximum=1.0)),
    'velocity_box_latency_s': ('float', dict(minimum=0.0, maximum=1.0)),
    # Stage 5 extension (experiment/cbf-reactivity, opt-in; defaults = shipped).
    'self_collision_cdot': ('str', dict(choices=('coded', 'exact', 'slide_only'))),
    'sc_rows_refresh': ('str', dict(choices=('snapshot', 'tick'))),
    'self_collision_pieces': ('str', dict(choices=('off', 'endpoints'))),
    'sc_state_delay_s': ('float', dict(minimum=0.0, maximum=0.5)),
    'sc_predict_s': ('float', dict(minimum=0.0, maximum=0.1)),
    'cbf_timing_diag': ('bool', dict()),
    'nominal_stamped_check_s': ('float', dict(minimum=0.0, maximum=600.0)),
    # 2026-12-01: opt-in computational optimisations (utils/compute_opts.py); '' = historical paths.
    'compute_opts': ('str', dict(allow_empty=True)),   # '' = every historical path
    # R4 (experiment/cbf-reactivity, opt-in): Wei et al. circulation inequality (utils/wei_circulation.py).
    'wei_circulation': ('str', dict(choices=('off', 'hard', 'soft'))),
    'wei_circ_length_scale': ('float', dict(positive=True, maximum=1.0)),
    'wei_circ_eta': ('float', dict(positive=True, maximum=1e4)),
    'wei_circ_d1': ('float', dict(positive=True, maximum=1e6)),
    'wei_circ_d2': ('float', dict(positive=True, maximum=1e4)),
    'wei_circ_d3': ('float', dict(minimum=0.0, maximum=10.0)),
    'wei_circ_d4': ('float', dict(minimum=0.0, maximum=1e6)),
    'wei_circ_d5': ('float', dict(positive=True, maximum=1e4)),
    'wei_circ_rho': ('float', dict(positive=True, maximum=1e9)),
    'wei_circ_slack_tol': ('float', dict(minimum=0.0, maximum=1.0)),
    'wei_circ_min_norm': ('float', dict(positive=True, maximum=1.0)),
    'joint_state_timeout': ('float', dict(positive=True, maximum=10.0)),
    'joint_state_freeze_timeout': ('float', dict(positive=True, maximum=10.0)),
    'joint_state_freeze_min_speed': ('float', dict(positive=True, maximum=5.0)),
    'k_brake': ('float', dict(minimum=0.0, maximum=100.0)),
    'min_confidence': ('float', dict(minimum=0.0, maximum=1.0)),
    'cbf_min_leverage': ('float', dict(minimum=0.0, maximum=10.0)),
    'cbf_tangential_gain': ('float', dict(minimum=0.0, maximum=10.0)),
    'cbf_tangential_engage_margin': ('float', dict(positive=True, maximum=1.0)),
    'cbf_tangential_filter_alpha': ('float', dict(minimum=0.0, maximum=0.98)),
    'cbf_tangential_max_bias': ('float', dict(positive=True, maximum=100.0)),
    'margin_gate_on_approach': ('bool', dict()),
    'margin_gate_ref_speed': ('float', dict(positive=True, maximum=2.0)),
    'enable_go_around': ('bool', dict()),
    'go_around_engage_margin': ('float', dict(positive=True, maximum=1.0)),
    'go_around_speed': ('float', dict(minimum=0.0, maximum=2.0)),
    'go_around_gain': ('float', dict(minimum=0.0, maximum=100.0)),
    'go_around_max_accel': ('float', dict(minimum=0.0, maximum=20.0)),
    'go_around_max_bias': ('float', dict(positive=True, maximum=100.0)),
    'go_around_horizon_s': ('float', dict(minimum=0.0, maximum=2.0)),
    'go_around_damping': ('float', dict(positive=True, maximum=1.0)),
    'go_around_turn_tau': ('float', dict(positive=True, maximum=10.0)),
    'go_around_release_factor': ('float', dict(minimum=1.0, maximum=5.0)),
    'go_around_max_jerk': ('float', dict(positive=True, maximum=1000.0)),
    'go_around_push_cut': ('float', dict(minimum=0.0, maximum=1.0)),
    # R6 (experiment/cbf-reactivity, opt-in, default off): TPPC v0 (utils/tppc.py).
    'tppc_enabled': ('bool', dict()),
    'tppc_preview_topic': ('str', dict()),
    'tppc_preview_max_age_s': ('float', dict(positive=True, maximum=2.0)),
    'tppc_obstacle_radius': ('float', dict(minimum=0.0, maximum=1.0)),
    'tppc_engage_margin': ('float', dict(positive=True, maximum=1.0)),
    'tppc_cut_margin': ('float', dict(minimum=0.0, maximum=1.0)),
    'tppc_commit_margin': ('float', dict(minimum=0.0, maximum=1.0)),
    'tppc_gain': ('float', dict(minimum=0.0, maximum=100.0)),
    'tppc_speed': ('float', dict(minimum=0.0, maximum=2.0)),
    'tppc_max_accel': ('float', dict(minimum=0.0, maximum=20.0)),
    'tppc_max_bias': ('float', dict(positive=True, maximum=100.0)),
    'tppc_max_jerk': ('float', dict(positive=True, maximum=1000.0)),
    'tppc_damping': ('float', dict(positive=True, maximum=1.0)),
    'tppc_turn_tau': ('float', dict(positive=True, maximum=10.0)),
    # R6 v1 (opt-in, default 'off' = v0): soft circulation row, lexicographic (utils/tppc.py, R4 machinery).
    'tppc_qp_row': ('str', dict(choices=('off', 'soft'))),
    'tppc_row_rho': ('float', dict(positive=True, maximum=1e9)),
    'tppc_row_slack_tol': ('float', dict(minimum=0.0, maximum=1.0)),
    # R6 v2 (opt-in, default 'geometric' = v0/v1): rollout selection among four circulation policies.
    'tppc_policy': ('str', dict(choices=('geometric', 'rollout'))),
    'tppc_v2_period_s': ('float', dict(positive=True, maximum=1.0)),
    'tppc_v2_horizon_s': ('float', dict(positive=True, maximum=3.0)),
    'tppc_v2_steps': ('int', dict(minimum=2, maximum=50)),
    'tppc_v2_hysteresis': ('float', dict(minimum=0.0, maximum=100.0)),
    'tppc_v2_dwell_s': ('float', dict(minimum=0.0, maximum=5.0)),
    # TPPC unified campaign (2026-12-18, opt-in, default 'bias' = v0/v1/v2 unchanged): circulation inside the
    # single safety QP, no bias. 'row' = v3, 'objective' = v4, 'row_task' = v5 (utils/tppc_qp.py).
    'tppc_formulation': ('str', dict(choices=('bias', 'row', 'objective', 'row_task'))),
    'tppc_circ_rho': ('float', dict(positive=True, maximum=1e6)),
    # TPPC final campaign (2026-12-19, opt-in, default 'predictive' = unchanged): the barrier that drives the
    # engagement weight of v3/v4/v5. 'reactive' = the current perceived gap instead of the preview minimum.
    'tppc_activation': ('str', dict(choices=('predictive', 'reactive'))),
    'joint_limit_rows_enabled': ('bool', dict()),
    'joint_limit_row_margin': ('float', dict(minimum=0.0, maximum=1.0)),
    'joint_limit_row_horizon': ('float', dict(positive=True, maximum=3.0)),
    'joint_limit_row_velocity_horizon': ('bool', dict()),
    'joint_limit_row_horizon_lead': ('float', dict(minimum=1.0, maximum=10.0)),
    'self_collision_rows_enabled': ('bool', dict()),
    'self_collision_row_margin': ('float', dict(minimum=0.0, maximum=0.5)),
    'self_collision_row_horizon': ('float', dict(positive=True, maximum=1.0)),
    'self_collision_max_rows': ('int', dict(minimum=1, maximum=32)),
    'self_collision_row_lead_s': ('float', dict(minimum=0.0, maximum=2.0)),
    'self_collision_row_release': ('float', dict(minimum=1.0, maximum=5.0)),
    'self_collision_gap_vel_alpha': ('float', dict(minimum=0.0, maximum=0.95)),
    'singularity_rows_enabled': ('bool', dict()),
    'singularity_sigma_floor': ('float', dict(positive=True, maximum=1.0)),
    'singularity_row_horizon': ('float', dict(positive=True, maximum=1.0)),
    'singularity_grad_eps': ('float', dict(positive=True, maximum=0.01)),
    'singularity_rot_scale': ('float', dict(positive=True, maximum=5.0)),
    'singularity_min_leverage': ('float', dict(minimum=0.0, maximum=1.0)),
    'singularity_frame': ('str', dict()),
    'velocity_box_margin': ('float', dict(positive=True, maximum=1.0)),
    'qddot_max_abs': ('float', dict(positive=True, maximum=50.0)),
    'state_governor_enabled': ('bool', dict()),
    'state_governor_directional': ('bool', dict()),
    'governor_qdot_band': ('float', dict(positive=True, maximum=3.0)),
    'governor_sigma_band': ('float', dict(positive=True, maximum=1.0)),
    'governor_sc_band': ('float', dict(positive=True, maximum=0.5)),
    'governor_resume_s': ('float', dict(minimum=0.0, maximum=10.0)),
    'governor_envelope_margin': ('float', dict(positive=True, maximum=1.0)),
    # SHP-2 study switches (experiment/cbf-reactivity, 2026-11-24): per-term
    # ablation and the diagnostic topic. Defaults reproduce the shipped governor.
    'governor_vel_enabled': ('bool', dict()),
    'governor_sing_enabled': ('bool', dict()),
    'governor_sc_enabled': ('bool', dict()),
    'state_governor_diag': ('bool', dict()),
    'state_governor_mode_fix': ('bool', dict()),
    'governor_qdot_deadband': ('float', dict(minimum=0.0, maximum=0.5)),
    'position_margin_rad': ('float', dict(minimum=0.0, maximum=0.5)),
    'position_brake_eta': ('float', dict(positive=True, maximum=1.0)),
    'obstacle_velocity_enabled': ('bool', dict()),
    'obstacle_velocity_alpha': ('float', dict(minimum=0.0, maximum=0.95)),
    'obstacle_velocity_max': ('float', dict(positive=True, maximum=10.0)),
    'obstacle_velocity_source': ('str', dict(choices=('residual', 'tracker'))),
    'obstacle_velocity_min_frames': ('int', dict(minimum=1, maximum=100)),
    # Rate-independent forms of the four devices that condition v_obs. Every
    # one of them is a DURATION; the frame counts they replace stay above as
    # fallbacks. 0 = use the frame-counted form (the pre-2026-09-21 path).
    'obstacle_velocity_dt_min_s': ('float', dict(minimum=0.0, maximum=0.5)),
    'obstacle_velocity_tau_s': ('float', dict(minimum=0.0, maximum=1.0)),
    'obstacle_velocity_median_s': ('float', dict(minimum=0.0, maximum=1.0)),
    'obstacle_velocity_rot_hold_s': ('float', dict(minimum=0.0, maximum=1.0)),
    'obstacle_velocity_min_span_s': ('float', dict(minimum=0.0, maximum=2.0)),
    # Fast-track trust (cbf_state_rows._fast_track): a young track whose
    # closing speed clears k sigma of its own covariance bypasses the span gate.
    'obstacle_velocity_fast_trust': ('bool', dict()),
    'obstacle_velocity_fast_min_frames': ('int', dict(minimum=1, maximum=100)),
    'obstacle_velocity_fast_speed': ('float', dict(positive=True, maximum=10.0)),
    'obstacle_velocity_fast_k_sigma': ('float', dict(minimum=0.0, maximum=10.0)),
    'obstacle_velocity_fast_max': ('float', dict(positive=True, maximum=10.0)),
    'velocity_feedforward_min_span_s': ('float', dict(minimum=0.0, maximum=2.0)),
    # [Hz] the perception rate the gates are sized with BEFORE the stream has
    # been measured. A claim about the camera profile, corrected at runtime.
    'obstacle_input_rate_hz': ('float', dict(positive=True, maximum=1000.0)),
    'obstacle_velocity_residual_floor': ('bool', dict()),
    'obstacle_velocity_median': ('int', dict(minimum=1, maximum=15)),
    'obstacle_velocity_track_deadband': ('float', dict(minimum=0.0, maximum=1.0)),
    'obstacle_velocity_residual_floor_gap': ('float', dict(minimum=0.0, maximum=2.0)),
    'enable_uncertainty_margin': ('bool', dict()),
    'uncertainty_k_sigma': ('float', dict(minimum=0.0, maximum=10.0)),
    'uncertainty_margin_alpha': ('float', dict(minimum=0.0, maximum=0.99)),
    # Sensor range uncertainty: prices the raw depth READING's own noise,
    # independent of (and additive with) uncertainty_margin above, which
    # prices the tracker's velocity covariance. See cbf_state_rows.
    # sensor_range_uncertainty.
    'enable_sensor_range_uncertainty': ('bool', dict()),
    'sensor_range_f_px': ('float', dict(positive=True, maximum=5000.0)),
    'sensor_range_baseline_m': ('float', dict(positive=True, maximum=1.0)),
    'sensor_range_sigma_d_px': ('float', dict(minimum=0.0, maximum=10.0)),
    'sensor_range_k_sigma': ('float', dict(minimum=0.0, maximum=10.0)),
    'sensor_range_margin_max': ('float', dict(positive=True, maximum=1.0)),
    'enable_lateral_evasion': ('bool', dict()),
    'lateral_evasion_gain': ('float', dict(minimum=0.0, maximum=50.0)),
    'lateral_evasion_max_bias': ('float', dict(positive=True, maximum=100.0)),
    'lateral_evasion_authority': ('float', dict(positive=True, maximum=1.0)),
    'lateral_evasion_engage_ratio': ('float', dict(minimum=0.0, maximum=1.0)),
    'lateral_evasion_v_min': ('float', dict(positive=True, maximum=2.0)),
    'enable_outrun_evasion': ('bool', dict()),
    'outrun_evasion_margin': ('float', dict(positive=True, maximum=2.0)),
    'outrun_evasion_ramp_start': ('float', dict(minimum=0.0, maximum=1.0)),
    'outrun_evasion_accel': ('float', dict(minimum=0.0, maximum=20.0)),
    'outrun_evasion_gain': ('float', dict(minimum=0.0, maximum=50.0)),
    'outrun_evasion_v_ref': ('float', dict(positive=True, maximum=5.0)),
    'outrun_evasion_v_min': ('float', dict(positive=True, maximum=2.0)),
    'outrun_evasion_max_bias': ('float', dict(minimum=0.0, maximum=100.0)),
    'outrun_evasion_filter_alpha': ('float', dict(minimum=0.0, maximum=0.99)),
    'outrun_evasion_engage_gap': ('float', dict(minimum=0.0, maximum=2.0)),
    'outrun_evasion_v_avail_floor': ('float', dict(minimum=0.0, maximum=5.0)),
    'enable_livelock_escape': ('bool', dict()),
    'livelock_stall_s': ('float', dict(positive=True, maximum=30.0)),
    'livelock_ramp_s': ('float', dict(positive=True, maximum=10.0)),
    'livelock_max_s': ('float', dict(positive=True, maximum=30.0)),
    'livelock_cooldown_s': ('float', dict(minimum=0.0, maximum=60.0)),
    'livelock_progress_window_s': ('float', dict(positive=True, maximum=5.0)),
    'livelock_progress_thr': ('float', dict(positive=True, maximum=5.0)),
    'livelock_dnorm_thr': ('float', dict(positive=True, maximum=50.0)),
    'livelock_gain': ('float', dict(minimum=0.0, maximum=20.0)),
    'livelock_engage_gap': ('float', dict(minimum=0.0, maximum=2.0)),
    'livelock_nominal_min': ('float', dict(minimum=0.0, maximum=20.0)),
    'enable_zone_ladder': ('bool', dict()),
    # Ladder boundaries and blend width as MULTIPLES of d_safe, not metres.
    'zone_r_notice': ('float', dict(positive=True, maximum=10.0)),
    'zone_r_active': ('float', dict(positive=True, maximum=10.0)),
    'zone_r_priority': ('float', dict(positive=True, maximum=10.0)),
    'zone_r_hold': ('float', dict(positive=True, maximum=10.0)),
    'zone_blend_r': ('float', dict(minimum=0.0, maximum=5.0)),
    'zone_k0_notice': ('float', dict(positive=True, maximum=500.0)),
    'zone_k1_notice': ('float', dict(positive=True, maximum=100.0)),
    'zone_k0_priority': ('float', dict(positive=True, maximum=500.0)),
    'zone_k1_priority': ('float', dict(positive=True, maximum=100.0)),
    'zone_slack_m_priority': ('float', dict(positive=True, maximum=1.0)),
    'zone_slack_m_hold': ('float', dict(positive=True, maximum=1.0)),
    'zone_task_priority_cut': ('float', dict(minimum=0.0, maximum=1.0)),
    'zone_resume_s': ('float', dict(minimum=0.0, maximum=10.0)),
    # SHP-1 ablation switch: false bypasses only the filter's task fade (STEP 3a).
    'zone_task_fade_enabled': ('bool', dict()),
    'obstacle_velocity_normal_rot_max': ('float', dict(minimum=0.0, maximum=1.6)),
    'obstacle_velocity_identity_jump': ('float', dict(minimum=0.0, maximum=1.0)),
    'accept_inaccurate_qp': ('bool', dict()),
    'qp_failure_policy': ('str', dict(choices=('brake', 'box_only'))),
    'accel_box_clip_to_limits': ('bool', dict()),
    'enable_latency_compensation': ('bool', dict()),
    'latency_t_blind': ('float', dict(minimum=0.0, maximum=1.0)),
    'latency_k_sigma': ('float', dict(minimum=0.0, maximum=10.0)),
    'latency_margin_max': ('float', dict(positive=True, maximum=1.0)),
    'distance_capture_age_max': ('float', dict(positive=True, maximum=10.0)),
    'distance_capture_skew_tol': ('float', dict(positive=True, maximum=1.0)),
    'enable_velocity_feedforward': ('bool', dict()),
    'obstacle_decel_assumed': ('float', dict(positive=True, maximum=50.0)),
    'velocity_feedforward_gain': ('float', dict(minimum=0.0, maximum=50.0)),
    'velocity_braking_margin_max': ('float', dict(positive=True, maximum=1.0)),
    'velocity_feedforward_min_frames': ('int', dict(minimum=1, maximum=100)),
    'enable_vobs_in_hdot': ('bool', dict()),
    'vobs_hdot_max': ('float', dict(positive=True, maximum=10.0)),
    # Curvature term of ḧ (OSCBF_ALIGNMENT_PLAN.md Task 2). The radius is an
    # UPPER bound on the obstacle's radius of curvature, so a LARGER value is
    # the conservative one (bigger ρ_c → smaller κ → tighter row); the clamp
    # bounds how much of the row κ can ever relax.
    'enable_curvature_term': ('bool', dict()),
    'curvature_obstacle_radius': ('float', dict(minimum=0.0, maximum=10.0)),
    'curvature_kappa_max': ('float', dict(minimum=0.0, maximum=50.0)),
    # R10 (opt-in, default 'off'): the two omitted terms of h_ddot as LOWER BOUNDS (utils/hocbf_terms.py).
    # 'measured' = kappa from the fitted rotation of the perceived normal, confidence lower bound, >= 0, capped at
    # ||v_perp||^2/d_ctr. Mutually exclusive with enable_curvature_term (constant radius).
    'hocbf_geometric_term': ('str', dict(choices=('off', 'measured'))),
    'hocbf_geometric_window_s': ('float', dict(positive=True, maximum=2.0)),
    # 'bound' = -a_max on every tracked row (declared ||a_o|| <= a_max); 'estimate' = tracker a_hat minus
    # z*sigma, within [-a_max, 0]. a_max must be > 0 when on (a declared modelling assumption, no default).
    'hocbf_obstacle_accel': ('str', dict(choices=('off', 'bound', 'estimate'))),
    'hocbf_obstacle_accel_max': ('float', dict(minimum=0.0, maximum=50.0)),
    'hocbf_obstacle_accel_sigma': ('float', dict(minimum=0.0, maximum=50.0)),
    # ── Evidence-conditioned barrier trust (three novelties, all default OFF) ──
    # Shared thesis: the barrier should trust and relax its rows by what the
    # perception chain has actually EARNED on this row, measured, instead of by
    # hand-set constants or by a velocity covariance that does not predict the
    # error that actually hurts (the DISTANCE being optimistic).
    #
    # N1 — quantile-calibrated, evidence-keyed distance margin. One scalar
    # tightening per row, picked by an evidence class derived from fields
    # already on LinkDistance: fresh (a confirmed track updated this frame),
    # young (below the frame gate), coasting (present but not updated), or
    # untracked (track_id 0). Every value is a tightening in metres, so every
    # value can only ever make a row harder; 0.0 disables a class.
    'enable_evidence_margin': ('bool', dict()),
    'evidence_margin_fresh_m': ('float', dict(minimum=0.0, maximum=0.5)),
    'evidence_margin_young_m': ('float', dict(minimum=0.0, maximum=0.5)),
    'evidence_margin_coasting_m': ('float', dict(minimum=0.0, maximum=0.5)),
    'evidence_margin_untracked_m': ('float', dict(minimum=0.0, maximum=0.5)),
    'evidence_coast_grace_s': ('float', dict(minimum=0.0, maximum=5.0)),
    # N2 — occlusion-aware obstacle memory. A confirmed track that was CLOSE
    # and then vanished keeps its row alive at a conservatively propagated
    # position for memory_hold_s, because on a manipulator the thing that most
    # often hides the obstacle is the robot's own body and the self-mask then
    # deletes it from the depth image. The row is ADDED, never substituted for
    # a live one, so the mechanism can only add constraints.
    'enable_obstacle_memory': ('bool', dict()),
    'memory_hold_s': ('float', dict(minimum=0.0, maximum=5.0)),
    'memory_trigger_gap_m': ('float', dict(minimum=0.0, maximum=2.0)),
    'memory_min_frames': ('int', dict(minimum=1, maximum=100)),
    # Bound on how wrong the constant-velocity propagation may be, in m/s. The
    # remembered surface is eroded by this times the age, so a memory row is
    # strictly more conservative the longer it is held.
    'memory_inflate_speed_mps': ('float', dict(minimum=0.0, maximum=5.0)),
    # R8 (opt-in): a row for EVERY control point that saw the vanished track, not
    # only the last one processed; and n̂ᵀv + erosion rate in the row's ḣ.
    'memory_all_control_points': ('bool', dict()),
    'memory_hdot_terms': ('bool', dict()),
    # Self-occlusion test. OFF by default, and then the memory is time-bounded
    # only. ON, the camera origin in the BASE frame must be given, and a memory
    # whose last-seen point is NOT in the robot's own shadow is released at
    # once: nothing explains its absence, so it most likely left. The shadow is
    # the set of points whose ray from the camera passes within
    # memory_self_radius_m of the robot's own control-point polyline.
    'memory_require_occlusion': ('bool', dict()),
    'memory_camera_x': ('float', dict(minimum=-10.0, maximum=10.0)),
    'memory_camera_y': ('float', dict(minimum=-10.0, maximum=10.0)),
    'memory_camera_z': ('float', dict(minimum=-10.0, maximum=10.0)),
    'memory_self_radius_m': ('float', dict(minimum=0.0, maximum=0.5)),
    # The self-mask test the release actually uses. The exclusion mask is a
    # DILATED SILHOUETTE with a depth gate (fr3_complete.yaml `mask:`), so the
    # halo is angular: 12 px at fx 431.5 = 0.0278 rad, doubled for the EE to
    # match ee_mask_dilate_px. The depth tolerance is that config's
    # depth_gate_bias_m + depth_gate_tol_m = 0.06 + 0.10.
    'memory_mask_halo_rad': ('float', dict(minimum=0.0, maximum=0.5)),
    'memory_mask_depth_tol_m': ('float', dict(minimum=0.0, maximum=1.0)),
    # N3 — curvature radius MEASURED from the rotation of the contact normal
    # instead of assumed. n_hatdot = (I - n n^T) v_rel / rho_c, so
    # rho_c = ||v_perp|| / ||n_hatdot|| is observable from the normal the
    # perception chain already publishes. A flat surface (a desk, a wall) gives
    # ||n_hatdot|| -> 0, hence rho_c -> inf and kappa -> 0, which is exactly the
    # row the constant-radius version over-relaxed. The estimate is only ever
    # used when it is LARGER than the constant-radius value, so this can only
    # shrink kappa relative to enable_curvature_term alone.
    # ── Self-Shadow Barrier (SSB) ───────────────────────────────────────────
    # The rows built on the depth returns the robot's OWN self-filter deleted
    # (franka_experiments/utils/self_shadow.py; the measurement side is the
    # `ssb_*` block under `distance:` in fr3_complete.yaml). Both halves must
    # be on: this flag alone produces nothing, because without
    # `distance.ssb_enabled` no `shadow_*` field is ever written.
    #
    # OFF by default, and off means no row, no slack used and no change to any
    # other family — the `ssb` slack COLUMN exists either way so the decision
    # vector has one layout per build rather than one per flag.
    'ssb_rows_enabled': ('bool', dict()),
    # [m] safety distance for the SSB family ONLY. Deliberately smaller than
    # `d_safe`: a shadow row is the lowest-trust constraint in the problem, it
    # engages at a few centimetres from the arm's own surface by construction
    # (the recoverable band is 4-10 cm in front of it), and a large value here
    # would make a false positive violent instead of merely conservative.
    'ssb_d_safe': ('float', dict(minimum=0.0, maximum=0.5)),
    # [m] gap below which a shadow produces a row at all, with `ssb_row_release`
    # as the hysteresis multiplier on the way out — the same engage/release
    # discipline the self-collision family uses, and for the same reason: a row
    # that appears and disappears on alternate rebuilds changes n_c and throws
    # away OSQP's warm start every time.
    'ssb_row_horizon': ('float', dict(minimum=0.0, maximum=1.0)),
    'ssb_row_release': ('float', dict(minimum=1.0, maximum=5.0)),
    'ssb_max_rows': ('int', dict(minimum=0, maximum=32)),
    # [s] how long a shadow row survives a frame in which its measurement is
    # missing. A shadow is a per-frame pixel measurement with no track behind
    # it, so it flickers across the support and guard thresholds; 0 disables
    # the hold and makes every row strictly this frame's.
    'ssb_hold_s': ('float', dict(minimum=0.0, maximum=2.0)),
    # [m/s] the held surface is eroded by this times the age, so a longer hold
    # is strictly MORE conservative rather than a stale certainty. Same device
    # as memory_inflate_speed_mps. 0 holds the measurement unchanged.
    'ssb_inflate_speed_mps': ('float', dict(minimum=0.0, maximum=5.0)),
    # Slack price of the SSB family. BELOW rho_slack on purpose: when a shadow
    # row and an obstacle row disagree the obstacle row — backed by a
    # measurement the pipeline believed — must win, and a shadow row must be
    # able to buy its way out rather than deadlock the arm on a surface whose
    # identity is the thing in doubt.
    'rho_slack_ssb': ('float', dict(positive=True)),
    # Cap on the SSB family's slack variable. 1e6 = the preallocated default,
    # i.e. fully soft. 0.0 makes the SSB rows HARD, which is a legitimate
    # experiment and can render the QP infeasible — the fallback ladder then
    # reports it (fb=[full, box, brake]) rather than absorbing it.
    'ssb_slack_max': ('float', dict(minimum=0.0)),
    'curvature_radius_from_normal': ('bool', dict()),
    'curvature_normal_window_s': ('float', dict(minimum=0.0, maximum=2.0)),
    # Noise floor subtracted from the measured ||n_hatdot|| [rad/s]. Noise
    # INFLATES the measured rotation, which would shrink rho_c and inflate
    # kappa, so subtracting a floor is the conservative direction.
    'curvature_normal_rate_floor': ('float', dict(minimum=0.0, maximum=50.0)),
    'enable_velocity_standoff': ('bool', dict()),
    # Ranges WIDENED (2.0 -> 5.0 s, 1.0 -> 2.0 m) so the ISO parameterisation
    # fits inside them: with iso_enabled the filter sets time_s = T_r + v_h/a_s
    # and max = v_h*(T_r+T_s), which at the placeholder constants is 2.1 s and
    # 4.2 m. The YAML values are unchanged; this is validation, not
    # configuration, and a bound that rejects the standard's own arithmetic is
    # the wrong bound. cbf_safety_filter._iso_configure WARNS when the ISO
    # values still have to be clamped to these.
    'velocity_standoff_time_s': ('float', dict(minimum=0.0, maximum=5.0)),
    'velocity_standoff_max': ('float', dict(positive=True, maximum=2.0)),
    'velocity_standoff_alpha': ('float', dict(minimum=0.0, maximum=0.99)),
    'enable_weighted_slack': ('bool', dict()),
    'slack_weight_max': ('float', dict(minimum=1.0, maximum=100.0)),
    'slack_weight_rho': ('float', dict(positive=True, maximum=3.0)),
    'slack_weight_rho_qlim': ('float', dict(minimum=0.0, maximum=6.0)),
    'slack_weight_alpha': ('float', dict(positive=True, maximum=50.0)),
    'retreat_cap_enabled': ('bool', dict()),
    'retreat_cap_base_speed': ('float', dict(minimum=0.0, maximum=5.0)),
    'retreat_cap_obstacle_gain': ('float', dict(minimum=0.0, maximum=5.0)),
    'retreat_cap_depth_gain': ('float', dict(minimum=0.0, maximum=50.0)),
    'retreat_cap_depth_speed_ref': ('float', dict(minimum=0.0, maximum=5.0)),
    'retreat_cap_engage_gap': ('float', dict(positive=True, maximum=2.0)),
    'retreat_cap_max_speed': ('float', dict(positive=True, maximum=5.0)),
    'retreat_cap_horizon_s': ('float', dict(positive=True, maximum=2.0)),
    'retreat_excess_speed_max': ('float', dict(minimum=0.0, maximum=5.0)),
    'link_speed_rows_enabled': ('bool', dict()),
    'link_speed_max': ('float', dict(positive=True, maximum=5.0)),
    'link_speed_reaction_s': ('float', dict(positive=True, maximum=2.0)),
    'link_speed_v_at_d_safe': ('float', dict(positive=True, maximum=5.0)),
    'link_speed_horizon_s': ('float', dict(positive=True, maximum=2.0)),
    'link_speed_activate_frac': ('float', dict(minimum=0.0, maximum=1.0)),
    'cbf_h_recovery_alpha': ('float', dict(minimum=0.0, maximum=0.95)),
    'cbf_hdot_filter_alpha': ('float', dict(minimum=0.0, maximum=0.95)),
    'state_box_relax_s': ('float', dict(positive=True, maximum=1.0)),
    'slew_box_enabled': ('bool', dict()),
    'slew_yields_to_state_box': ('bool', dict()),
    'brake_slew_limited': ('bool', dict()),
    'max_qddot_delta': ('float', dict(positive=True, maximum=100.0)),
    'slew_rate_compensation': ('bool', dict()),
    'slew_dt_ratio_max': ('float', dict(minimum=1.0, maximum=100.0)),
    'diag_vel_ratio_thr': ('float', dict(minimum=0.0)),
    'osqp_max_iter': ('int', dict(positive=True)),
    # Hard-constraint ablation campaign (EXPERIMENTAL, simulation only, 2026-12-16; defaults = shipped).
    # Parsed and validated by cbf_safety_filter (tokens: obs/sc/qlim/sing/spd; accel/velocity/position/slew).
    'hard_campaign_enabled': ('bool', dict()),
    'hard_campaign_hard_families': ('str', dict()),
    'hard_campaign_box_terms': ('str', dict()),
    'hard_campaign_diag_csv': ('str', dict()),
    # Minimal-architecture campaign (EXPERIMENTAL, simulation only, 2026-12-18; defaults = shipped).
    'minimal_campaign_qp_slew': ('bool', dict()),
    'minimal_campaign_firmware_envelope': ('bool', dict()),
    'tppc_study_shadow': ('bool', dict()),
    'tppc_study_log': ('str', dict()),
    'qp_row_block': ('int', dict(minimum=1, maximum=256)),
    'qp_thread_fifo_prio': ('int', dict(minimum=0, maximum=99)),
    # R1: which rclpy executor cbf_safety_filter.main() spins the node with.
    # 'multi' = MultiThreadedExecutor(num_threads=3), the historical behaviour;
    # 'single' = SingleThreadedExecutor. Scheduling only; no control effect.
    'executor_mode': ('str', dict(choices=('multi', 'single'))),
    'diag_period_s': ('float', dict(minimum=0.0)),
    'diag_disable_gc': ('bool', dict()),
    'diag_qddot_alpha': ('float', dict(minimum=0.0, maximum=1.0)),
    'tick_gap_warn_factor': ('float', dict(positive=True)),

    # ── ISO 10218-1/-2:2025 layer ────────────────────────────────────────────
    # Values, tags and derivations live in config/fr3_control.yaml; only the
    # type and the validation range are here, as for every other key. Distances
    # cap at 2.0 m, speeds at 5.0 m/s, times at 5.0 s — wide enough for any
    # cell this package can plausibly describe, narrow enough that a decimal
    # slip in the YAML is a startup failure rather than a silent derating of
    # the barrier.
    'iso_enabled': ('bool', dict()),
    'iso_mode': ('str', dict(choices=('automatic', 'reduced'))),
    'iso_t_reaction': ('float', dict(positive=True, maximum=5.0)),
    'iso_a_stop': ('float', dict(positive=True, maximum=20.0)),
    'iso_v_human': ('float', dict(positive=True, maximum=5.0)),
    'iso_c_intrusion': ('float', dict(minimum=0.0, maximum=2.0)),
    'iso_z_depth': ('float', dict(minimum=0.0, maximum=2.0)),
    'iso_z_robot': ('float', dict(minimum=0.0, maximum=2.0)),
    'iso_v_pfl': ('float', dict(positive=True, maximum=5.0)),
    'iso_tcp_reduced_speed': ('float', dict(positive=True, maximum=5.0)),
    'iso_ssm_speed_rows': ('bool', dict()),
    'iso_monitor_enabled': ('bool', dict()),
    'iso_speed_tol': ('float', dict(minimum=0.0, maximum=5.0)),
    'iso_monitor_ticks': ('int', dict(positive=True, maximum=1000)),
    'iso_stop_tau': ('float', dict(positive=True, maximum=5.0)),
    'iso_stop_requires_reset': ('bool', dict()),
    'iso_distance_hold_max_s': ('float', dict(positive=True, maximum=5.0)),
    'iso_empty_frame_max_s': ('float', dict(positive=True, maximum=5.0)),
    'iso_brake_frac_min': ('float', dict(minimum=0.0, maximum=1.0)),
    'iso_brake_frac_ticks': ('int', dict(positive=True, maximum=1000)),
    'iso_tau_rate_max': ('float', dict(positive=True, maximum=1000.0)),
}

#: Read straight from the YAML onto the namespace, without declaring them as
#: ROS parameters — their types (a string list, an optional float) are outside
#: what :mod:`utils.params` validates, and both are consumed once at
#: construction rather than tuned live.
CBF_RAW_KEYS = ('self_collision_safety_distance', 'self_collision_exclude_pairs',
                'qddot_accel_limits')


def load_cbf_config(node, pkg: str = 'franka_experiments',
                    rel: str = 'config/fr3_control.yaml'):
    """Load the CBF filter's configuration and declare every parameter.

    Args:
        node: The node to declare the parameters on.
        pkg / rel: Where the configuration lives. Defaults to the file the
            torque-control stack actually launches with.

    Returns:
        ``(topics, P)`` — the raw ``topics:`` mapping, and a namespace with one
        attribute per entry of :data:`CBF_PARAM_SPEC`, named exactly as the YAML
        key so a call site greps straight to the configuration and to
        ``ros2 param list``. ``P.config_path`` carries the file it actually
        read: that is the INSTALLED copy, not the one being edited, and the
        difference between the two is a whole class of startup failure.

    Raises:
        KeyError: a spec entry has no value in the YAML.
        ValueError: a value is outside its declared bounds.
    """
    from franka_experiments.utils.params import declare_from_spec
    path = os.path.join(get_package_share_directory(pkg), rel)
    cfg = load_package_yaml(pkg, rel)
    P = declare_from_spec(node, cfg['params'], CBF_PARAM_SPEC, source=path)
    P.config_path = path
    # Two values the declare_* helpers cannot express, attached to the same
    # namespace so call sites do not need a second source: a LIST of strings,
    # and an OPTIONAL float whose None means "leave the xacro default alone".
    # Not ROS parameters, therefore not retunable at runtime — which is correct,
    # both are consumed once at construction to build the capsule model.
    for k in CBF_RAW_KEYS:
        setattr(P, k, cfg['params'].get(k))
    return cfg['topics'], P
