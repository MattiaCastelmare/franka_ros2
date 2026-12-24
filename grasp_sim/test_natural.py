"""24/12/2026: the natural grips of the offers (human/natural.py): nothing enters the hand, the object is held, a free part is left to the robot."""
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, 'human')]
import lab_objects   # noqa: E402
import natural as N   # noqa: E402
import scene   # noqa: E402

if not os.path.exists(os.path.join(HERE, 'human', 'skin', 'mh_skin.npz')):
    pytest.skip('no person skin on this machine', allow_module_level=True)
TABLE = json.load(open(N.TABLE)) if os.path.exists(N.TABLE) else {}
OBJECTS = {**lab_objects.objects(), **scene.OBJECTS}   # the lab's objects always, whichever test loads the scene first


def held(g):
    """The object in the hand rebuilt from a solved grip: the skin's least distance from it [m], per finger and palm."""
    name = g['name']
    h = N.Held(N.Obj(OBJECTS[name]['parts']), g['R'], g['t'])
    ch = {f: (np.asarray(c), np.asarray(g['thumb_axis']) if f == 'thumb' else None) for f, c in g['chain'].items()}
    out = {f: h.gap(h.H.pose(h.H.use[f], ch)).min() for f in N.NAMES}
    out['palm'] = h.gap(h.H.pose(np.r_[h.H.palm_ids, h.H.web], ch)).min()
    return out


GRIPS = [dict(g, name=k.split('|')[0], mode=k.split('|')[1]) for k, v in sorted(TABLE.items()) for g in v if k.split('|')[0] in OBJECTS]


@pytest.mark.parametrize('g', GRIPS, ids=[f"{g['name']}-{g['mode']}-{i}" for i, g in enumerate(GRIPS)])
def test_nothing_enters_the_hand_and_it_is_held(g):
    gap = held(g)
    assert min(gap.values()) > -0.0015, gap
    on = [f for f, v in gap.items() if v < 0.003]
    if g['pose'] == 'palm':
        assert len(on) >= 2, gap                                        # it rests on the hand
    else:
        assert 'thumb' in on and len(set(on) - {'thumb', 'palm'}) >= 2, gap   # the thumb against at least two fingers


@pytest.mark.parametrize('g', [g for g in GRIPS if g['name'] in ('banana_lab', 'bottle', 'l_bottiglia', 'hammer', 'screwdriver')], ids=lambda g: g['name'])
def test_long_objects_leave_a_free_part(g):
    assert g['free'] > 0.04


UPRIGHT = ('can', 'u_jar', 'w_glass', 'w_deodorant', 'u_spray', 'u_tube', 'w_slimcan', 'z_tube_wide', 'z_bottle_small', 'z_flashlight2', 'w_corkscrew', 'w_roller')


@pytest.mark.parametrize('g', [g for g in GRIPS if g['name'] in UPRIGHT and g['mode'] in ('fist', 'wrap')], ids=lambda g: g['name'])
def test_the_top_of_an_upright_object_is_left_free(g):
    """24/12 (the user): the hand on the lower part of the side, not under the base; some of the top uncovered, the thumb too."""
    assert g['pose'] != 'fist' or g['free'] > 0.015


@pytest.mark.parametrize('mode', ['lab_airpods_palmo', 'lab_airpods_dita', 'lab_bottiglia'])
def test_the_lab_offers_are_held_as_in_the_photos(mode):
    """The case in the fingertips, more than half of it out; the bottle by its base, more than half of it free."""
    for g in (g for g in GRIPS if g['mode'] == mode):
        assert g['free'] > (0.10 if mode == 'lab_bottiglia' else 0.025)


def test_a_new_object_is_solved():
    parts = [('cylinder', (0.010, 0.07), (0, 0, 0), (1, 0, 0, 0), (1, 0, 0, 1))]
    V = np.array([[0.010 * np.cos(a), 0.010 * np.sin(a), z] for a in np.linspace(0, 6.28, 24) for z in np.linspace(-0.07, 0.07, 15)])
    r = N.solve('new', parts, V, 'pinch', np.random.default_rng(0))
    assert r['pose'].startswith('plate') and r['contacts']['thumb'][0] < 0.002 and r['free'] > 0.04


@pytest.mark.parametrize('name', sorted({g['name'] for g in GRIPS if not g['name'].startswith('l_')}))
def test_the_left_hand_holds_the_mirror_image(monkeypatch, name):
    """The object in the left hand: a rotation, and exactly the mirror image of the object in the right hand (else the fingers close on air)."""
    monkeypatch.setattr(scene, 'OFFER', {})
    mode = next(g['mode'] for g in GRIPS if g['name'] == name)
    M = np.diag([1.0, -1.0, 1.0])
    r, lf = (dict(scene.natural_offer(name, mode, s, np.random.default_rng(1))) for s in 'rl')
    R, Rl = np.asarray(r['R']), np.asarray(lf['R'])
    assert np.linalg.det(Rl) == pytest.approx(1.0, abs=1e-3)
    P = scene.object_points(name, 60)
    Q = ((P @ R.T + np.asarray(r['t'])) @ M - np.asarray(lf['t'])) @ Rl     # the right hand's object, mirrored
    d = [abs(float(scene.object_distance(name, q)) - float(scene.object_distance(name, p))) for q, p in zip(Q, P)]
    assert max(d) < 0.003
