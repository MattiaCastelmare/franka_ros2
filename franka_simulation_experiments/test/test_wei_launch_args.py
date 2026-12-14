"""R4 (experiment/cbf-reactivity, 2026-12-01): Wei circulation keys of gz_cbf_stack.

The wei_* keys and cbf_tangential_gain (so the comparison arms can switch the legacy tangential bias off in
condition full) are accepted by stage5_set:=, the circulation diagnostic is bagged, and the shipped yaml keeps
the mechanism off and the tangential bias at its shipped gain.
"""
import importlib.util
import os

import yaml

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location(
    'gz_cbf_stack_launch_r4', os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py'))
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)
KEYS = ('wei_circulation', 'wei_circ_length_scale', 'wei_circ_eta', 'wei_circ_d1', 'wei_circ_d2',
        'wei_circ_d3', 'wei_circ_d4', 'wei_circ_d5', 'wei_circ_rho', 'wei_circ_slack_tol',
        'wei_circ_min_norm', 'cbf_tangential_gain')


def _yaml():
    path = os.path.join(HERE, '..', '..', 'franka_experiments', 'config', 'fr3_control.yaml')
    with open(path) as f:
        return yaml.safe_load(f)['params']


def test_keys_accepted_and_declared_with_inert_defaults():
    p = _yaml()
    for k in KEYS:
        assert k in L._STAGE5_KEYS and k in p
    assert p['wei_circulation'] == 'off' and p['cbf_tangential_gain'] == 0.5


def test_parse_and_bag():
    out = L._stage5_params({'stage5_set': 'wei_circulation=soft;cbf_tangential_gain=0.0'})
    assert out == {'wei_circulation': 'soft', 'cbf_tangential_gain': 0.0}
    assert L._stage5_params({'stage5_set': ''}) == {}
    assert '/NS_1/cbf_circulation_diag' in L.BAG_TOPICS
