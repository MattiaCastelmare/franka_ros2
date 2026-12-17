"""When generic placement fails use the named object's nominal pose on either hand."""
import numpy as np
import pytest

import scene


@pytest.mark.parametrize('name,mode', [('phone_lab', 'pinch'), ('hammer', 'fist'),
                                       ('u_spoon', 'pinch'), ('z_tube_wide', 'fist')])
def test_nominal_offer_mirrors_both_position_and_rotation(monkeypatch, name, mode):
    monkeypatch.setattr(scene, 'OFFER', {'pen': {'t': [9] * 3, 'R': np.eye(3)}})
    monkeypatch.setattr(scene._grips(), 'place', lambda *args: None)
    rng = np.random.default_rng(0)
    right, left = [scene.offer_set(name, mode, side, rng) for side in 'rl']
    mirror = np.diag([1., -1., 1.])
    assert np.linalg.norm(right['t']) < .25
    assert (right['side'], left['side']) == ('r', 'l')
    assert left['posture'] == right['posture'] + '_l'
    assert left['mode'] == right['mode'] == mode
    assert not left['skin'] and not right['skin']
    np.testing.assert_allclose(left['t'], mirror @ right['t'])
    np.testing.assert_allclose(left['R'], mirror @ right['R'] @ mirror)
    assert scene.offer_set(name, 'invalid', 'l', rng) is None
