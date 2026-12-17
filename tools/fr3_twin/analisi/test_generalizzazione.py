from generalizzazione import GROUPS, band, failure, stats


def test_separate_objects_and_offer_counts():
    objects = [v.split(',') for v in GROUPS.values()]
    assert [len(g) for g in objects] == [6, 9, 21, 7, 12]
    assert len({obj for group in objects for obj in group}) == 55
    assert [band(r) for r in (.91, .9, .7, .5, .49)] == ['>90%', '70–90%', '70–90%', '50–70%', '<50%']


def test_misses_count_for_forces_and_late_holds_count_for_time():
    good = dict(success=True, close_s=3., lift_s=5., hand_force_max_n=0., bump_n=3., outcome='ok')
    late = dict(good, lift_s=7.1)
    miss = dict(success=False, hand_force_max_n=0.001, bump_n=41., outcome='no grasp in 15 s')
    assert stats('a', [good, late, miss]) == '| a | 2/3 | 1 | 1 | 7.100 | 6.050 | 0.001 | 41.0 |'
    assert failure(late) == 'tempo'
    assert failure(miss) == 'contatto'
    assert failure(dict(miss, outcome='dropped')) == 'caduta'
    assert failure(dict(miss, hand_force_max_n=0.)) == 'presa non trovata'
    assert failure(dict(miss, hand_force_max_n=0., grasps=1)) == 'tempo'


def test_screening_is_disjoint_and_keeps_both_hands():
    from screening import SCREEN, meets_limits, verdict
    assert sum(2 * len(names.split(',')) for names in SCREEN.values()) == 46
    assert set(SCREEN) == {0, 1, 6}
    assert not set(SCREEN[6].split(',')) & set(','.join(GROUPS[k] for k in GROUPS if k.startswith('c-')).split(','))
    good = dict(success=True, close_s=3., lift_s=5., hand_force_max_n=0.)
    miss = dict(success=False, hand_force_max_n=0.)
    for n, needed in ((20, 17), (45, 39), (46, 40), (146, 125)):
        rows = [good] * needed + [miss] * (n - needed)
        assert meets_limits(rows, n)
        assert not meets_limits([miss] + rows[1:], n)
        assert not meets_limits(rows[:-1] + [dict(miss, hand_force_max_n=0.0001)], n)
        late = dict(good, lift_s=7.295)
        assert verdict([late] + rows[1:], n) == 'TOLLERANZA'
        assert not meets_limits([late, late] + rows[2:], n, tolerance=True)
        assert not meets_limits([dict(late, lift_s=7.296)] + rows[1:], n, tolerance=True)
        count = 3 if n == 146 else 1
        occasional = [dict(late, lift_s=8.695)] * count + rows[count:]
        assert verdict(occasional, n) == 'TOLLERANZA_1_SU_50'
        assert verdict([late] + occasional[:-1], n) == 'FAIL'
        assert verdict(occasional[:-1] + [dict(miss, hand_force_max_n=.001)], n) == 'FAIL'
        assert verdict(occasional[:-1] + [dict(good, lift_s=None)], n) == 'FAIL'
