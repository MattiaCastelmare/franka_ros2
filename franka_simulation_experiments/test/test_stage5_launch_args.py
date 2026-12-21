"""Stage 5 launch argument stage5_set of gz_cbf_stack (experiment/cbf-reactivity, 2026-11-25).

Empty must emit nothing (the yaml stands); only the allow-listed P1-P4 keys are accepted, so a
misspelt key is an error and never a silently dead override; the stamped nominal cannot be selected
without its publisher; the two new P1 topics are bagged.
"""
import importlib.util
import os
import re

import pytest

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location(
    'gz_cbf_stack_launch_s5', os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py'))
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)


def test_default_is_empty_and_emits_nothing():
    assert L._ARGS['stage5_set'][0] == ''
    assert L._stage5_params({'stage5_set': ''}) == {}
    assert L._stage5_params({'stage5_set': '   '}) == {}


def test_values_are_typed():
    out = L._stage5_params({'stage5_set': 'cbf_slack_mode=lexicographic;cbf_row_normalize=true;'
                                          'velocity_box_horizon_s=0.1'})
    assert out == {'cbf_slack_mode': 'lexicographic', 'cbf_row_normalize': True,
                   'velocity_box_horizon_s': 0.1}


def test_unknown_key_is_refused():
    with pytest.raises(RuntimeError, match='unknown key'):
        L._stage5_params({'stage5_set': 'cbf_slak_mode=lexicographic'})


def test_stamped_source_needs_the_publisher():
    with pytest.raises(RuntimeError, match='publish_stamped_nominal'):
        L._stage5_params({'stage5_set': 'nominal_source=stamped'})
    out = L._stage5_params({'stage5_set': 'nominal_source=stamped;publish_stamped_nominal=true'})
    assert out == {'nominal_source': 'stamped', 'publish_stamped_nominal': True}


def test_every_accepted_key_is_declared_by_a_node():
    """Each allow-listed key must exist in fr3_control.yaml params (the filter declares exactly those
    through CBF_PARAM_SPEC) or be one of the commander's own parameters."""
    import yaml
    path = os.path.join(HERE, '..', '..', 'franka_experiments', 'config', 'fr3_control.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['params']
    commander = ('publish_stamped_nominal', 'nominal_pub_qos_depth',
                 # R6 TPPC: the commander's task preview
                 'publish_task_preview', 'task_preview_horizon_s', 'task_preview_points')
    # R7: ref_<field> of utils/reference_phase.RefPhaseConfig, declared by obstacle_aware_commander
    phase = open(os.path.join(HERE, '..', '..', 'franka_experiments', 'franka_experiments', 'utils',
                              'reference_phase.py')).read()
    ref = [k for k in L._STAGE5_KEYS if k.startswith('ref_') and f'\n    {k[4:]}: ' in phase]
    # R9: def_<field> of utils/path_deform.DeformConfig, declared by path_deform_commander
    deform = re.findall(r'^    (\w+): (?:float|int) = ', open(os.path.join(
        HERE, '..', '..', 'franka_experiments', 'franka_experiments', 'utils', 'path_deform.py')).read(), re.M)
    missing = [k for k in L._STAGE5_KEYS if k not in params and k not in commander and k not in ref
               and not (k.startswith('def_') and k[4:] in deform)]
    assert missing == []


def test_bag_records_the_p1_topics():
    assert '/NS_1/qddot_nom_stamped' in L.BAG_TOPICS
    assert '/NS_1/cbf_nominal_diag' in L.BAG_TOPICS


def test_commander_keys_are_declared_by_the_commander():
    src = os.path.join(HERE, '..', '..', 'franka_experiments', 'franka_experiments', 'nodes',
                       'pentagon_qddot_commander.py')
    text = open(src).read()
    for k in ('publish_stamped_nominal', 'nominal_pub_qos_depth', 'publish_task_preview',
              'task_preview_horizon_s', 'task_preview_points'):
        assert f"declare_parameter('{k}'" in text


def test_reference_mode_ships_off_and_is_bagged():
    """R7: the default reference is the shipped one; the new topic is bagged."""
    assert L._ARGS['pentagon_reference'][0] == 'time'
    assert '/NS_1/reference_state' in L.BAG_TOPICS
    assert L._stage5_params({'stage5_set': 'ref_static_s=0.5'}) == {'ref_static_s': 0.5}
    assert L._stage5_params({'stage5_set': 'def_margin=0.03'}) == {'def_margin': 0.03}      # R9
