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
    for n, needed in ((20, 17), (45, 39), (46, 40), (48, 41), (146, 125)):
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


def test_minimum_held_per_group_cannot_be_compensated_by_other_groups():
    from generalizzazione import minimum_holds
    from screening import extended_verdict
    good = dict(success=True, close_s=3., lift_s=5., hand_force_max_n=0.)
    miss = dict(success=False, hand_force_max_n=0.)
    sizes = dict(zip(GROUPS, (48, 18, 42, 14, 24)))
    assert [minimum_holds(n) for n in sizes.values()] == [39, 15, 34, 12, 20]
    assert minimum_holds(10) == 8
    for group, n in sizes.items():
        groups = {name: [({}, [good] * count)] for name, count in sizes.items()}
        required = minimum_holds(n)
        rows = [good] * required + [miss] * (n - required)
        groups[group] = [({}, rows)]
        assert extended_verdict(groups) == 'PASS'
        rows[0] = miss
        assert extended_verdict(groups) == 'FAIL'
        del groups[group]
        assert extended_verdict(groups) == 'FAIL'


def test_paired_audit_is_proportional_and_reproducible():
    from collections import Counter
    from campione import sample_plan
    plan = list(sample_plan())
    assert plan == list(sample_plan())
    pairs = [(g, seed, obj) for g, seed, names in plan for obj in names.split(',')]
    assert len(set(pairs)) == len(pairs) == 24
    assert all(o in GROUPS[g].split(',') for g, _, o in pairs)
    assert Counter(g for g, _, _ in pairs) == {'a': 8, 'b': 3, 'c-palmo': 7, 'c-pinch': 2, 'c-pugno': 4}
    assert Counter(seed for g, seed, _ in pairs if g == 'a') == {2: 2, 3: 2, 4: 2, 5: 2}
    assert {o for g, _, o in pairs if g == 'a'} == set(GROUPS['a'].split(','))


def test_stratified_screen_keeps_reference_separate(tmp_path, monkeypatch):
    import campione
    import screening
    monkeypatch.setenv('FR3_PROFILE', 'seconda_vista')
    monkeypatch.setattr(screening, 'R', tmp_path)
    monkeypatch.setattr(screening, 'fingerprint', lambda: {})
    monkeypatch.setattr(screening, 'benchmark_issue', lambda runs: None)
    monkeypatch.setattr(screening, 'qualify', lambda *args, **kw: None)
    monkeypatch.setattr(screening, 'report', lambda *args: None)
    for seed in (0, 1):
        (tmp_path / f'ref_{seed}.json').touch()
    good = dict(success=True, close_s=3., lift_s=4., hand_force_max_n=0., bump_n=0.)
    miss = dict(good, success=False)
    monkeypatch.setattr(screening, 'trials', lambda name, seed, objects: ({}, [good] * (2 * len(objects.split(',')))))
    # 40/48 fails even though including the reference would give 60/68.
    data = {'a': [({}, [good] * 40 + [miss] * 8)]}
    monkeypatch.setattr(campione, 'audit', lambda *args, **kwargs: data)
    promoted = []
    monkeypatch.setattr(screening, 'run', lambda *args, **kw: promoted.append(True) or {})
    screening.screen('ref', 'sample', stratified=True)
    table = (tmp_path / 'tempo7/sample/screening/verifica.md').read_text()
    assert '20/20' in table and '40/48' in table and not promoted
    data['a'][0][1][-1] = good
    screening.screen('ref', 'other', stratified=True)
    assert promoted == [True]
