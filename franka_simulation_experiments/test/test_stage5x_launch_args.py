"""Stage 5 extension launch arguments of gz_cbf_stack (experiment/cbf-reactivity, 2026-11-26).

ff_armature_comp defaults to false (nothing emitted: qddot_to_torque keeps its all-zero
ff_armature, the real robot's model); the new filter keys are allow-listed and declared in
fr3_control.yaml with shipped defaults; the timing topic is bagged; a stamped nominal with a
commander that has no stamped publisher is refused (F-8-109).
"""
import importlib.util
import os

import pytest
import yaml

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location(
    'gz_cbf_stack_launch_s5x', os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py'))
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)
NEW = ('self_collision_cdot', 'sc_rows_refresh', 'sc_state_delay_s', 'sc_predict_s',
       'cbf_timing_diag', 'nominal_stamped_check_s')


def _yaml():
    path = os.path.join(HERE, '..', '..', 'franka_experiments', 'config', 'fr3_control.yaml')
    with open(path) as f:
        return yaml.safe_load(f)['params']


def test_ff_armature_comp_defaults_off():
    assert L._ARGS['ff_armature_comp'][0] == 'false'


def test_new_keys_are_accepted_and_shipped_defaults_are_inert():
    for k in NEW:
        assert k in L._STAGE5_KEYS
    p = _yaml()
    assert p['self_collision_cdot'] == 'coded'
    assert p['sc_rows_refresh'] == 'snapshot'
    assert p['sc_state_delay_s'] == 0.0 and p['sc_predict_s'] == 0.0
    assert p['cbf_timing_diag'] is False
    out = L._stage5_params({'stage5_set': 'self_collision_cdot=exact;sc_rows_refresh=tick;'
                                          'sc_state_delay_s=0.02;cbf_timing_diag=true'})
    assert out == {'self_collision_cdot': 'exact', 'sc_rows_refresh': 'tick',
                   'sc_state_delay_s': 0.02, 'cbf_timing_diag': True}


def test_timing_topic_is_bagged():
    assert '/NS_1/cbf_timing_diag' in L.BAG_TOPICS


def test_launch_source_refuses_stamped_without_pentagon():
    src = open(os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py')).read()
    assert "nominal_source=stamped needs motion:=pentagon" in src


@pytest.mark.parametrize('bad', ['self_collision_cdot=maybe', 'sc_rows_refresh=often'])
def test_yaml_choices_are_validated_by_the_spec(bad):
    from franka_experiments.utils.config import CBF_PARAM_SPEC
    k, v = bad.split('=')
    assert v not in CBF_PARAM_SPEC[k][1]['choices']
