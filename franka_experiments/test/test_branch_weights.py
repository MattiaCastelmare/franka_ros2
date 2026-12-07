"""utils/branch_weights.py: temperature, asymmetric filter, saturation, quantisation, lead hysteresis."""
import numpy as np
import pytest

from franka_experiments.utils.branch_weights import BranchWeights, BranchWeightsParams


def _bw(**kw):
    return BranchWeights(BranchWeightsParams(enabled=True, **kw), 3)


def test_defaults_pass_the_probabilities_through_with_the_floor():
    bw = _bw()
    w = bw.update(0.0, [0.97, 0.02, 0.01])
    assert w.sum() == pytest.approx(1.0) and w.min() >= 0.05 - 1e-12
    assert np.argmax(w) == 0 and bw.lead == 0


def test_temperature_flattens():
    hot = _bw(temperature=2.0, floor=0.0).update(0.0, [0.8, 0.15, 0.05])
    cold = _bw(floor=0.0).update(0.0, [0.8, 0.15, 0.05])
    assert hot[0] < cold[0] and hot[2] > cold[2]
    expected = np.sqrt([0.8, 0.15, 0.05])
    assert hot == pytest.approx(expected / expected.sum())


def test_filter_rises_fast_and_falls_slowly():
    bw = _bw(tau_rise=0.02, tau_fall=0.5, floor=0.0)
    bw.update(0.0, [0.9, 0.05, 0.05])
    bw.update(0.05, [0.1, 0.85, 0.05])
    # 50 ms later the new mode already shares the weight with the old one, which leaves slowly: both covered
    assert bw.filtered[1] > 0.45 and bw.filtered[0] > 0.45
    for k in range(2, 22):
        bw.update(0.05 * k, [0.1, 0.85, 0.05])
    assert bw.filtered[1] > 0.75 and bw.filtered[0] < 0.2


def test_lead_switches_only_past_the_margin():
    bw = _bw(switch_margin=0.15)
    bw.update(0.0, [0.5, 0.4, 0.1])
    assert bw.lead == 0
    bw.update(0.02, [0.45, 0.5, 0.05])      # ahead by 0.05: held
    assert bw.lead == 0 and bw.switches == 0
    bw.update(0.04, [0.3, 0.65, 0.05])      # ahead by 0.35: switches
    assert bw.lead == 1 and bw.switches == 1


def test_saturation_equalises_the_harmless_modes_only():
    bw = _bw(sat_distance=0.4, floor=0.0)
    w = bw.update(0.0, [0.6, 0.3, 0.1], mode_distance=[0.8, 0.9, 0.2])
    assert w[0] == pytest.approx(w[1]) and w[2] == pytest.approx(0.1)
    assert bw.lead == 0                      # the lead follows the probabilities, not the saturated weights
    w = _bw(sat_distance=0.4, floor=0.0).update(0.0, [0.6, 0.3, 0.1], mode_distance=[0.8, 0.1, 0.2])
    assert w == pytest.approx([0.6, 0.3, 0.1])   # one harmless mode: nothing to share


def test_quantised_weights_repeat_for_nearby_probabilities():
    bw = _bw(quantum=0.05)
    a = bw.update(0.0, [0.61, 0.30, 0.09])
    b = _bw(quantum=0.05).update(0.0, [0.62, 0.29, 0.09])
    assert tuple(a) == tuple(b)
    assert a.sum() == pytest.approx(1.0) and a.min() >= 0.05 - 1e-12
    assert np.allclose(a / 0.05, np.round(a / 0.05))
