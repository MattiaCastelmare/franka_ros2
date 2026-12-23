"""22/12/2026: steady D455 views of the held object overrule the D405's 'empty hand' (release.d405_says_empty, d405_veto_d455_hits)."""
from types import SimpleNamespace

import pytest

from franka_thales_experiments.follow.release import ReleaseMixin


@pytest.mark.parametrize('need, views, hold, empty', [(0, 30, 1.0, True), (15, 30, 1.0, False), (15, 5, 1.0, True), (15, 30, 0.4, True)])
def test_overruled_only_by_many_views_of_a_held_object(need, views, hold, empty):
    now = 10.0
    b = SimpleNamespace(d405_veto_n=3, phase='FOLLOW', phase_t=8.0, d405_veto_win=0.5, nf=lambda n: n, hold_score=hold, d405_veto_d455=need,
                        d405_raw=[(now - 0.03 * i, 2, True) for i in range(6)], look_hits=[now - 0.03 * i for i in range(views)])
    assert ReleaseMixin.d405_says_empty(b, now) is empty
