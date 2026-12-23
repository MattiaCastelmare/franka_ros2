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


@pytest.mark.parametrize('side', ['r', 'l'])
@pytest.mark.parametrize('name', ['cup', 'u_spray'])
def test_upright_container_is_held_by_a_vertical_fist(monkeypatch, name, side):
    """23/12: presented to the robot, the left fist was 27-53 deg off the vertical and the world straightened the cup inside the fingers."""
    G = scene._grips()
    monkeypatch.setattr(G, 'PRESENT', True)
    monkeypatch.setenv('GRASP_SIM_TURN_DEG', '30')
    rng = np.random.default_rng(3)
    monkeypatch.setattr(scene, 'OFFER', {name: scene.offer_set(name, 'fist', side, rng)})
    pose = scene.offer_pose_person('fist', side, rng, name)
    R, sg = np.asarray(pose['R']), -1. if side == 'r' else 1.
    assert np.degrees(np.arccos(np.clip(sg * R[2, 1], -1, 1))) < 5.                      # the thumb's axis up
    to_robot = -np.r_[np.asarray(pose['palm'])[:2], 0.]
    assert -R[:, 2] @ to_robot / np.linalg.norm(to_robot) < .35                           # never the back of the hand towards the robot


def test_robot_waiting_is_not_the_object_lifted():
    """23/12: the brain's HOLD (the hand taken back, the robot waits) read as the executor's HOLD (object lifted): the person let go of it."""
    import grasp_sim as S
    if S.MSGS != 'franka_thales_msgs':
        pytest.skip('only the thales brain has its own HOLD')
    read = {p: S.PHASE_ALIAS.get(p, p) for p in ('HOLD', 'LIFT', 'GRIP', 'DESCEND', 'FOLLOW')}
    assert read == {'HOLD': 'WAIT', 'LIFT': 'HOLD', 'GRIP': 'CLOSE', 'DESCEND': 'APPROACH', 'FOLLOW': 'PREGRASP'}
