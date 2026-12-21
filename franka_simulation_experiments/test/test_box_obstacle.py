"""TPPC final campaign (2026-12-19): the sim-only box obstacle (shape: box). Spheres must be unchanged."""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'franka_simulation', 'scripts'))

from simexp import scenario_catalog as sc  # noqa: E402
from simexp.truth_geometry import half_extents_of, surface_gaps  # noqa: E402


def _cps(points, r=0.02):
    return [dict(point=np.asarray(p, float), radius=r) for p in points]


def test_sphere_gaps_unchanged_when_half_extents_are_none():
    cps = _cps([[0.3, 0.1, 0.2], [0.0, 0.0, 0.0]])
    C = [[0.0, 0.2, 0.2], [0.5, 0.5, 0.5]]
    a = surface_gaps(cps, C, [0.05, 0.06])
    b = surface_gaps(cps, C, [0.05, 0.06], [None, None])
    np.testing.assert_array_equal(a, b)


def test_box_gap_is_the_exact_signed_point_to_box_distance():
    he = [0.04, 0.09, 0.04]
    c = np.array([0.4, -0.25, 0.45])
    pts = [c + [0.10, 0.0, 0.0],            # face: 0.10 - 0.04
           c + [0.10, 0.15, 0.0],           # edge region: hypot(0.06, 0.06)
           c + [0.10, 0.15, 0.08],          # corner region: norm(0.06, 0.06, 0.04)
           c + [0.01, 0.0, 0.0]]            # inside: -(0.04 - 0.01)
    g = surface_gaps(_cps(pts, r=0.0), [c], [0.0], [he])[:, 0]
    np.testing.assert_allclose(g, [0.06, np.hypot(0.06, 0.06), np.linalg.norm([0.06, 0.06, 0.04]), -0.03],
                               atol=1e-12)
    # control-point radius and obstacle radius subtract as for spheres
    g2 = surface_gaps(_cps(pts[:1], r=0.03), [c], [0.01], [he])[0, 0]
    assert g2 == pytest.approx(0.06 - 0.03 - 0.01)


def test_catalog_carries_shape_and_size_only_for_the_box():
    box = sc.resolve('pentagon_on_path_box', 0)['obstacles'][0]
    ball = sc.resolve('pentagon_on_path', 0)['obstacles'][0]
    assert box['shape'] == 'box' and box['size'] == [0.08, 0.18, 0.08] and box['radius'] == 0.0
    assert 'shape' not in ball and 'size' not in ball
    assert half_extents_of([box, ball]) == [[0.04, 0.09, 0.04], None]
    assert box['p0'] == ball['p0']


def test_fast_lateral_is_the_lateral_scenario_with_half_the_period():
    a = sc.resolve('pentagon_lateral_osc', 0)['obstacles'][0]
    b = sc.resolve('pentagon_lateral_osc_fast', 0)['obstacles'][0]
    assert b['period'] == pytest.approx(a['period'] / 2.0)
    for k in ('p0', 'radius', 'law', 'axis', 'amplitude', 'phase_deg'):
        assert a[k] == b[k]


def test_gz_world_writes_a_box_visual_and_keeps_spheres():
    from utils import gz_world
    box = dict(name='obstacle_0', radius=0.0, shape='box', size=[0.08, 0.18, 0.08], p0=[0.4, -0.25, 0.45])
    ball = dict(name='obstacle_1', radius=0.05, p0=[0.4, -0.25, 0.45])
    xb, xs = gz_world.obstacle_models([box, ball])
    eb = ET.fromstring(xb)
    assert eb.find('.//visual/geometry/box/size').text.split() == ['0.08', '0.18', '0.08']
    assert eb.find('.//collision') is None
    assert ET.fromstring(xs).find('.//visual/geometry/sphere/radius') is not None
