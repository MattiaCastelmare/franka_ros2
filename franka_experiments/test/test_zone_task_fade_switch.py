"""SHP-1 ablation switch: ``zone_task_fade_enabled`` bypasses the zone ladder's
nominal-command fade (cbf_safety_filter STEP 3a) and nothing else.

Experiment branch ``experiment/cbf-reactivity``. Default ``false`` since
2026-11-24 (decision D-8-2, Gazebo A/B study zone_fade_ab_20261124); before that
the fade was always on. Re-enable with ``zone_task_fade_enabled:=true`` on
``gz_cbf_stack.launch.py`` or ``torque_control_stack.launch.py``.

Two kinds of test:

* configuration and source checks (no ROS): the key exists with default false,
  is declared as a bool, and is read in exactly one place — the STEP 3a guard;
  the constraint builder (row gains, slack multipliers) never reads it;
* node-level checks: the REAL ``CBFSafetyFilter`` is spun in a subprocess
  (``_zone_fade_node_probe.py``) with a held state, a fixed nominal and one
  obstacle at a chosen measured gap, once per arm. They need the installed
  ``fr3_control.yaml`` to carry the key (rebuild after editing it).
"""
import json
import os
import re
import subprocess
import sys

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.join(HERE, '..')
FILTER = os.path.join(PKG, 'franka_experiments', 'nodes', 'cbf_safety_filter.py')


# ── configuration and source ────────────────────────────────────────────────

def test_the_yaml_default_is_fade_off():
    with open(os.path.join(PKG, 'config', 'fr3_control.yaml')) as f:
        params = yaml.safe_load(f)['params']
    assert params['zone_task_fade_enabled'] is False


def test_no_other_config_sets_the_switch():
    """Nothing but fr3_control.yaml may carry the key: no launch default,
    condition or override file can silently turn the fade back on."""
    roots = [os.path.join(PKG, 'config'),
             os.path.join(PKG, '..', 'franka_simulation_experiments', 'config')]
    hits = []
    for r in roots:
        for dp, _, fs in os.walk(r):
            for f in fs:
                if not f.endswith(('.yaml', '.yml', '.json')):
                    continue
                text = open(os.path.join(dp, f)).read()
                # a key (YAML `key:` or JSON `"key":`), not a mention in a comment
                if re.search(r'^[^#\n]*["\']?zone_task_fade(_enabled)?["\']?\s*:', text, re.M):
                    hits.append(os.path.relpath(os.path.join(dp, f), PKG))
    assert hits == [os.path.join('config', 'fr3_control.yaml')]


def test_the_switch_is_a_declared_bool():
    from franka_experiments.utils.config import CBF_PARAM_SPEC
    assert CBF_PARAM_SPEC['zone_task_fade_enabled'][0] == 'bool'


def test_the_switch_guards_step_3a_and_nothing_else():
    src = open(FILTER).read()
    uses = [m.start() for m in re.finditer(r'zone_task_fade_enabled', src)]
    guard = 'if self._zones is not None and P.zone_task_fade_enabled:'
    assert guard in src
    # the guard sits on the task-switch block (the one that calls task_weight)
    i = src.index(guard)
    assert 'self._zones.task_weight(d_zone, self._dt_qp)' in src[i:i + 1500]
    # every other mention is a comment or the start-up log line
    code_uses = [u for u in uses if not src[src.rfind('\n', 0, u):u].lstrip().startswith('#')]
    lines = [src[src.rfind('\n', 0, u) + 1:src.find('\n', u)].strip() for u in code_uses]
    assert all(guard in ln or ln.startswith("f'task_fade=") for ln in lines), lines


def test_no_other_module_reads_the_switch():
    """Row gains and slack multipliers come from the constraint builder's own
    ladder (cbf_state_rows); the state governor, the evasion biases and the
    QP assembly live elsewhere. None of them may depend on the switch."""
    root = os.path.join(PKG, 'franka_experiments')
    readers = []
    for dp, _, fs in os.walk(root):
        for f in fs:
            if f.endswith('.py') and 'zone_task_fade_enabled' in open(os.path.join(dp, f)).read():
                readers.append(os.path.relpath(os.path.join(dp, f), root))
    assert sorted(readers) == ['nodes/cbf_safety_filter.py', 'utils/config.py']


def test_the_gazebo_launch_default_is_off():
    src = open(os.path.join(PKG, '..', 'franka_simulation_experiments', 'launch',
                            'gz_cbf_stack.launch.py')).read()
    assert "'zone_task_fade_enabled': ('false'," in src
    assert "SetParameter(name='zone_task_fade_enabled', value=zone_task_fade)" in src
    # the campaign's old argument name is refused, never silently ignored
    assert "'zone_task_fade': (''," in src
    assert "if p['zone_task_fade'].strip():\n        raise RuntimeError" in src


def _filter_params(**over):
    """cbf_safety_filter's parameter dicts in the hardware launch's expansion."""
    pytest.importorskip('launch')
    sys.path.insert(0, HERE)
    from _launch_snapshot import snapshot
    launch = os.path.join(PKG, 'launch', 'torque_control_stack.launch.py')

    def walk(x):
        if isinstance(x, dict):
            if x.get('__type__') == 'Node' and x.get('node_executable') == 'cbf_safety_filter':
                yield x['parameters']
            for v in x.values():
                yield from walk(v)
        elif isinstance(x, list):
            for v in x:
                yield from walk(v)
    found = list(walk(snapshot(launch, **over)))
    assert len(found) == 1
    merged = {}
    for d in found[0]:
        if isinstance(d, dict):
            merged.update(d)
    return merged


def test_the_hardware_launch_leaves_the_yaml_default_when_unset():
    p = _filter_params()
    assert 'zone_task_fade_enabled' not in p      # -> fr3_control.yaml: false
    assert p['enable_zone_ladder'] in (True, 'true', 'True')   # ladder itself still on


@pytest.mark.parametrize('arg, want', [('true', True), ('false', False)])
def test_the_hardware_launch_passes_an_explicit_setting(arg, want):
    p = _filter_params(zone_task_fade_enabled=arg)
    assert p['zone_task_fade_enabled'] in (want, str(want).lower(), str(want))
    assert p['enable_zone_ladder'] in (True, 'true', 'True')


def test_callers_without_the_argument_get_no_override():
    """bag_replay and ball_closed_loop call _cbf_parameters with their own p,
    which has no zone_task_fade_enabled key: the yaml default must apply."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        '_tcs_for_test', os.path.join(PKG, 'launch', 'torque_control_stack.launch.py'))
    tcs = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(tcs)
    except Exception as e:                                   # noqa: BLE001
        pytest.skip(f'launch module not importable here: {e}')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    ctx = LaunchContext()
    p = {e.name: perform_substitutions(ctx, e.default_value)
         for e in tcs.generate_launch_description().entities
         if isinstance(e, DeclareLaunchArgument)}
    p.pop('zone_task_fade_enabled')                 # a caller that never heard of it
    for d in tcs._cbf_parameters(p):
        assert 'zone_task_fade_enabled' not in d


# ── the real node ───────────────────────────────────────────────────────────

def _probe(gap, *ros_args):
    pytest.importorskip('rclpy')
    try:
        from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter  # noqa: F401
    except Exception as e:                                  # noqa: BLE001
        pytest.skip(f'cbf_safety_filter not importable here: {e}')
    cmd = [sys.executable, os.path.join(HERE, '_zone_fade_node_probe.py'), str(gap),
           '--ros-args', '-p', 'enable_zone_ladder:=true', *ros_args]
    env = dict(os.environ, ROS_DOMAIN_ID=str(150 + os.getpid() % 50), ROS_LOCALHOST_ONLY='1')
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=90, env=env, cwd=HERE)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith('PROBE ')]
    assert line, f'probe produced no report (rc {p.returncode}):\n{p.stdout[-2000:]}\n{p.stderr[-2000:]}'
    r = json.loads(line[-1][6:])
    # steady within the output filters' settling (measured spread <= 1.2e-3 rad/s²)
    assert r['n_out'] > 50 and r['qddot_safe_spread'] < 5e-3, r
    return r


@pytest.fixture(scope='module')
def arms():
    """gap 0.01 m = hold rung, 0.045 m = priority band, 0.30 m = no fade (d_safe 0.10)."""
    out = {}
    for gap in (0.01, 0.045, 0.30):
        out[gap] = {flag: _probe(gap, '-p', f'zone_task_fade_enabled:={flag}')
                    for flag in ('true', 'false')}
    return out


def test_the_node_default_is_fade_off():
    """No parameter given: the installed fr3_control.yaml decides (rebuild after
    editing it). At the hold rung the ladder would fade fully; off, it never runs."""
    r = _probe(0.01)
    assert r['fade_flag'] is False
    assert r['ladder_task_w'] == pytest.approx(1.0) and r['diag_w_task'] == pytest.approx(1.0)
    assert max(r['k0_row']) == pytest.approx(50.0)     # gain schedule still on


def test_the_flag_reaches_the_node(arms):
    for gap in arms:
        assert arms[gap]['true']['fade_flag'] is True
        assert arms[gap]['false']['fade_flag'] is False
        # the ladder object exists in both arms: the switch does not turn the ladder off
        assert arms[gap]['true']['zones'] and arms[gap]['false']['zones']


def test_enabled_fades_the_nominal_inside_the_ladder(arms):
    assert arms[0.01]['true']['ladder_task_w'] == pytest.approx(0.0)
    assert 0.3 < arms[0.045]['true']['ladder_task_w'] < 0.8
    assert arms[0.30]['true']['ladder_task_w'] == pytest.approx(1.0)


def test_disabled_never_runs_the_fade(arms):
    for gap in arms:
        r = arms[gap]['false']
        assert r['ladder_task_w'] == pytest.approx(1.0)   # task_weight() never called
        assert r['diag_w_task'] == pytest.approx(1.0)


def test_disabled_changes_the_command_only_where_the_fade_acts(arms):
    on, off = arms[0.01]['true'], arms[0.01]['false']
    assert np.max(np.abs(np.subtract(on['qddot_safe_mean'], off['qddot_safe_mean']))) > 0.05
    on, off = arms[0.30]['true'], arms[0.30]['false']
    np.testing.assert_allclose(on['qddot_safe_mean'], off['qddot_safe_mean'], atol=1e-6)


def test_row_gains_and_slack_columns_are_identical_in_both_arms(arms):
    """HOCBF gain scheduling and the slack multipliers (inside G) are built by
    the constraint builder; the switch must not move them at any rung."""
    for gap in arms:
        on, off = arms[gap]['true'], arms[gap]['false']
        assert on['k0_row'] is not None and on['k0_row'] == off['k0_row']
        assert on['k1_row'] == off['k1_row']
        np.testing.assert_array_equal(np.asarray(on['G']), np.asarray(off['G']))
    # and the ladder really is scheduling at the hold rung (priority gains, k0 50)
    assert max(arms[0.01]['true']['k0_row']) == pytest.approx(50.0)
