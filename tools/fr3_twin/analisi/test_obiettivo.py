"""Metrics for the digital twin, using only the recorded trial fields."""
from obiettivo import benchmark_issue, held_times, low_contact, report, target_met


def test_time_includes_the_last_attempt_once():
    row = dict(success=True, close_s=4.2, phases=[
        (4., 'CLOSE'), (4.7, 'HOLD'), (7., 'CLOSE'), (7.8, 'HOLD')])
    assert held_times(row) == (4.2, 5.)
    assert held_times(dict(row, lift_s=5.003)) == (4.2, 5.003)
    assert held_times(dict(row, lift_s=3.)) == (4.2, None)
    row['phases'].pop()
    assert held_times(row) == (4.2, None)
    row['success'] = False
    assert held_times(row) == (None, None)


def test_failed_contacts_and_missing_data_are_not_clean_successes(capsys):
    trial = dict(success=True, close_s=4.1, phases=[(6., 'CLOSE'), (6.9, 'HOLD')])
    report('test', [trial, dict(trial, hand_force_max_n=0.),
                    dict(trial, success=False, hand_force_max_n=7.),
                    dict(trial, close_s=4.5, hand_force_max_n=0.)])
    output = capsys.readouterr().out
    assert 'successful close within 5 s 3/4' in output
    assert 'lift within 5 s 2/4' in output
    assert 'lift within 5 s and 0 N 1/4' in output
    assert 'peak hand force 7.00 N (3/4 measured)' in output


def test_direct_contact_and_object_impact_are_separate():
    good = dict(hand_force_max_n=0., bump_n=12., clearance_cm=0.1)
    assert low_contact(good, 5.)
    assert not low_contact(good, None)
    assert not low_contact(good, 5.001)
    for change in (dict(hand_force_max_n=0.1), dict(bump_n=30.), dict(clearance_cm=-0.1), dict(bump_n=None)):
        assert not low_contact(dict(good, **change), 4.)


def test_clips_flag_late_lifts_and_even_small_contacts():
    from taglia_obiettivo import why
    good = dict(success=True, close_s=3.9, lift_s=4.8, hand_force_max_n=0., bump_n=0., clearance_cm=1.)
    assert not why(good)[0]
    for change in (dict(lift_s=5.1), dict(lift_s=None), dict(hand_force_max_n=0.1), dict(bump_n=None)):
        assert why(dict(good, **change))[0]


def test_twenty_offers_require_a_strict_majority_and_zero_on_every_trial(capsys):
    good = dict(success=True, close_s=4., lift_s=5., hand_force_max_n=0.)
    slow = dict(good, lift_s=5.1)
    miss = dict(good, success=False)
    rows = [good] * 9 + [slow] * 8 + [miss] * 3

    def verdict(trials):
        report('profile', trials)
        return capsys.readouterr().out.strip().split()[-1]

    assert verdict(rows) == 'PASS'
    assert verdict(rows[:-1] + [slow]) == 'FAIL'  # 9/18
    assert verdict(rows[:-4] + [miss] * 4) == 'FAIL'  # 16/20
    for peak in (None, 0.0001, float('nan')):
        assert verdict(rows[:-1] + [dict(miss, hand_force_max_n=peak)]) == 'FAIL'
    assert held_times(dict(good, close_s=-1.)) == (None, None)


def test_max_lift_includes_every_held_trial_and_accepts_exactly_seven():
    good = dict(success=True, close_s=3., lift_s=4., hand_force_max_n=0.)
    rows = [good] * 16 + [dict(good, success=False, lift_s=None)] * 3
    assert target_met(rows + [dict(good, lift_s=7.)])
    for late in (7.001, None, float('nan'), 2.):
        assert not target_met(rows + [dict(good, lift_s=late)])
    assert not target_met(rows + [dict(success=True, hand_force_max_n=0., close_s=6., phases=[(6., 'CLOSE'), (7.1, 'HOLD')])])


def test_small_force_is_visible_in_video_and_clip_reason():
    from obiettivo import hand_force_text
    from taglia_obiettivo import why
    assert hand_force_text(0.) == '0.00 N'
    assert hand_force_text(0.001) == '0.001 N'
    trial = dict(success=True, close_s=3., lift_s=4., hand_force_max_n=0.001)
    assert '0.001 N' in why(trial)[0][0]


def test_target_rejects_mixed_duplicate_or_incomplete_runs(capsys):
    env = dict(GRASP_SIM_STRICT_CONTACT='1', POSE_ARGS='-p rules_dump_dir:=a',
               BRAIN_ARGS='-p pregrasp_m:=0.075', FOLLOWER_ARGS='-p rate:=200.0')
    meta = dict(seed='0', env=env, exit_code=0, summary={'n': 10})
    rows = [dict(key=i, withdrawal_verified=True, success=True, close_s=3., lift_s=4., hand_force_max_n=0.) for i in range(10)]
    other = dict(meta, seed='1', env=dict(env, POSE_ARGS='-p rules_dump_dir:=b'))
    assert benchmark_issue([(meta, rows), (other, rows)]) is None
    for incomplete in (False, None):
        assert benchmark_issue([(meta, rows[:-1] + [dict(rows[-1], withdrawal_verified=incomplete)])])
    for bad in (None, meta, dict(other, summary=None), dict(other, exit_code=1),
                dict(other, env=dict(env, GRASP_SIM_STRICT_CONTACT='0')),
                dict(other, env=dict(env, BRAIN_ARGS='-p pregrasp_m:=0.08'))):
        issue = benchmark_issue([(meta, rows), (bad, rows)])
        report('profile', rows * 2, issue)
        assert 'target not evaluated' in capsys.readouterr().out
