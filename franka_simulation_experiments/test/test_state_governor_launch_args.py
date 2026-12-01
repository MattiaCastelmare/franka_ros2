"""SHP-2 study launch arguments of gz_cbf_stack (experiment/cbf-reactivity, 2026-11-24).

Empty arguments must emit no override (the yaml stands: the shipped configuration); each argument
maps to exactly the cbf_safety_filter parameters it names; a condition that sets one of those keys
itself is refused, because its node-specific value would silently win over the global SetParameter.
"""
import importlib.util
import os

import pytest

HERE = os.path.dirname(__file__)
spec = importlib.util.spec_from_file_location(
    'gz_cbf_stack_launch', os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py'))
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)

FULL = {'stack_args': {'zone_ladder': 'true', 'cbf_param_overrides': '{"executor_mode": "multi"}'}}


def _p(**kw):
    p = {'state_governor': '', 'state_governor_terms': '', 'state_governor_diag': 'false',
         'state_governor_fix': '', 'condition': 'full'}
    p.update(kw)
    return p


def test_defaults_emit_nothing():
    assert L._state_governor_params(_p(), FULL) == {}


def test_declared_defaults_are_the_neutral_values():
    for k, v in (('state_governor', ''), ('state_governor_terms', ''),
                 ('state_governor_diag', 'false'), ('state_governor_fix', '')):
        assert L._ARGS[k][0] == v


def test_bag_records_the_diagnostic_topic():
    assert '/NS_1/state_governor_diag' in L.BAG_TOPICS


@pytest.mark.parametrize('v,exp', [('true', True), ('false', False), ('FALSE', False)])
def test_master_switch(v, exp):
    assert L._state_governor_params(_p(state_governor=v), FULL) == {'state_governor_enabled': exp}


@pytest.mark.parametrize('terms,exp', [
    ('sing,sc', (False, True, True)), ('vel,sc', (True, False, True)),
    ('vel,sing', (True, True, False)), ('none', (False, False, False)),
    ('vel,sing,sc', (True, True, True))])
def test_terms(terms, exp):
    out = L._state_governor_params(_p(state_governor_terms=terms), FULL)
    assert (out['governor_vel_enabled'], out['governor_sing_enabled'],
            out['governor_sc_enabled']) == exp


def test_fix_and_diag():
    out = L._state_governor_params(_p(state_governor_fix='true', state_governor_diag='true'), FULL)
    assert out == {'state_governor_mode_fix': True, 'governor_qdot_deadband': 0.02,
                   'state_governor_diag': True}


@pytest.mark.parametrize('kw', [dict(state_governor='yes'), dict(state_governor_terms='vel,foo'),
                                dict(state_governor_diag='1'), dict(state_governor_fix='on')])
def test_bad_values_are_refused(kw):
    with pytest.raises(RuntimeError):
        L._state_governor_params(_p(**kw), FULL)


def test_condition_that_sets_the_key_itself_is_refused():
    cond = {'stack_args': {'cbf_param_overrides': '{"state_governor_enabled": false}'}}
    with pytest.raises(RuntimeError, match='override'):
        L._state_governor_params(_p(state_governor='true'), cond)
    assert L._state_governor_params(_p(), cond) == {}
