"""Stage 5 P1 (experiment/cbf-reactivity): the stamped-nominal callback and the STEP 2 gate pair each
nominal with ITS OWN publication stamp, also when the QP tick (another executor thread) reads the
nominal just before a newer sample arrives.

The two CBFSafetyFilter methods are driven on a stand-in object, so no ROS graph is needed.
"""
from types import SimpleNamespace

import numpy as np
import pytest

M = pytest.importorskip('franka_experiments.nodes.cbf_safety_filter')
from franka_experiments.utils.stamped_nominal import NominalAgeStats  # noqa: E402


class _Log:
    def warn(self, *a, **k):
        pass


def _fake(now):
    f = SimpleNamespace()
    f.P = SimpleNamespace(nom_max_age_s=0.05, nom_timeout=0.5, nom_future_tol_s=0.005)
    f._nom_stats = NominalAgeStats(nominal_period=0.01)
    f._nom_pub_stamp = (None, None)
    f._nom = None
    f._nom_diag_pub = None
    f._t = now
    f._now = lambda: f._t
    f.get_logger = lambda: _Log()
    return f


def _msg(pub, val=0.0):
    sec = int(pub)
    return SimpleNamespace(data=[val] * 7, header=SimpleNamespace(
        stamp=SimpleNamespace(sec=sec, nanosec=int(round((pub - sec) * 1e9)))))


def test_tick_pairs_the_nominal_it_read_with_its_own_stamp():
    f = _fake(10.000)
    M.CBFSafetyFilter._on_qddot_nom_stamped(f, _msg(9.990, 1.0))
    nom = f._nom                                       # the tick reads _nom ...
    f._t = 10.002
    M.CBFSafetyFilter._on_qddot_nom_stamped(f, _msg(10.001, 2.0))   # ... a newer sample lands
    f._t = 10.003
    assert M.CBFSafetyFilter._stamped_nominal_gate(f, 10.003, nom)  # its own stamp: fresh
    assert f._nom_stats.counts['none'] == 0


def test_stale_nominal_is_rejected_with_its_own_stamp():
    f = _fake(20.0)
    M.CBFSafetyFilter._on_qddot_nom_stamped(f, _msg(19.905))
    assert not M.CBFSafetyFilter._stamped_nominal_gate(f, 20.0, f._nom)
    assert f._nom_stats.counts['stale'] == 1


def test_unknown_nominal_is_none_not_another_stamp():
    f = _fake(5.0)
    M.CBFSafetyFilter._on_qddot_nom_stamped(f, _msg(4.999))
    foreign = M.NomSnap(np.zeros(7), 5.0)
    assert not M.CBFSafetyFilter._stamped_nominal_gate(f, 5.0, foreign)
    assert f._nom_stats.counts['none'] == 1
