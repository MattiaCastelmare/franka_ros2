#!/usr/bin/env python3
"""Compare closure, lift and peak hand contact. python3 obiettivo.py NAME=RUN,RUN ..."""
import json
from pathlib import Path
import shlex
import sys

import numpy as np

R = Path(__file__).resolve().parents[3] / 'risultati'


def held_times(row):
    """Seconds from the first offer to the last close and its confirmed lift."""
    close = row.get('close_s')
    if not row['success'] or close is None or not np.isfinite(close) or close < 0:
        return None, None
    if 'lift_s' in row:
        lift = row['lift_s']
        return close, lift if lift is not None and np.isfinite(lift) and lift >= close else None
    # In the twin GRIP is logged as CLOSE and the transition to LIFT as HOLD.
    # close_s already includes retries. Never pair a retry with a previous lift.
    start = lift = None
    for t, phase, *_ in row.get('phases', []):
        if phase == 'CLOSE':
            start, lift = t, None
        elif phase == 'HOLD' and start is not None and lift is None and t >= start:
            lift = round(close + (t - start), 2)
    return close, lift


def low_contact(row, lift):
    """Twin benchmark only. Missing measurements do not count as zero force."""
    bump = row.get('bump_n')
    gap = row.get('clearance_cm')
    return (lift is not None and lift <= 5 and row.get('hand_force_max_n') == 0
            and bump is not None and 0 <= bump < 30 and gap is not None and gap >= 0)


def hand_force_text(peak):
    """Keep small nonzero contacts visible in reports and video labels."""
    if peak is None or not np.isfinite(peak):
        return 'n.d.'
    return f'{peak:.3g} N' if 0 < peak < 0.01 else f'{peak:.2f} N'


def benchmark_issue(series):
    """Keep historical metrics readable, but qualify only complete, comparable runs."""
    seen = set()
    profile = None
    for meta, rows in series:
        if not meta or meta.get('exit_code') != 0 or (meta.get('summary') or {}).get('n') != len(rows):
            return 'incomplete run or missing metadata'
        env = meta.get('env', {})
        if env.get('GRASP_SIM_STRICT_CONTACT') != '1':
            return 'contact during withdrawal not verified'
        if not rows or any(row.get('withdrawal_verified') is not True for row in rows):
            return 'incomplete withdrawal measurements'
        settings = {k: v for k, v in env.items() if k.startswith('GRASP_SIM_') and k != 'GRASP_SIM_VIDEO'}
        for field in ('BRAIN_ARGS', 'POSE_ARGS', 'FOLLOWER_ARGS'):
            if field not in env:
                return 'missing profile'
            settings[field] = [arg for arg in shlex.split(env[field]) if not arg.startswith('rules_dump_dir:=')]
        if profile is not None and settings != profile:
            return 'mixed profiles'
        profile = settings
        for row in rows:
            key = (int(meta['seed']), row['key'])
            if key in seen:
                return 'repeated trial'
            seen.add(key)
    return None


def target_met(rows):
    """All held trials must have a valid lift time, including retries."""
    lifts = [held_times(r)[1] for r in rows if r['success']]
    return (len(rows) == 20 and len(lifts) >= 17
            and all(r.get('hand_force_max_n') == 0 for r in rows)
            and all(t is not None and t <= 7 for t in lifts)
            and 2 * sum(t <= 5 for t in lifts) > len(lifts))


def report(name, rows, issue=None):
    n = len(rows)
    if not n:
        print(f'{name:10s} no trials')
        return
    held = sum(r['success'] for r in rows)
    times = [held_times(r) for r in rows]
    close = [t for t, _ in times if t is not None]
    lift = [t for _, t in times if t is not None]
    fast = sum(t <= 5 for t in close)
    confirmed = sum(t <= 5 for t in lift)
    maximum = f'{max(lift):.3f} s' if lift and len(lift) == held else 'unknown'
    peaks = [r.get('hand_force_max_n') for r in rows]
    measured = [f for f in peaks if f is not None and np.isfinite(f)]
    clean = sum(t is not None and t <= 5 and f == 0 for (_, t), f in zip(times, peaks))
    low = sum(low_contact(r, t) for r, (_, t) in zip(rows, times))
    bumps = [r['bump_n'] for r in rows if r.get('bump_n') is not None and np.isfinite(r['bump_n'])]
    impact = f'{max(bumps):.1f} N' if bumps else 'unknown'
    force = hand_force_text(max(measured)) if measured else 'unknown'
    stats = 'no measured closing times'
    if close:
        stats = f'mean {np.mean(close):.1f} s, median {np.median(close):.1f}, p90 {np.percentile(close, 90):.1f}'
    print(f'{name:10s} held {held}/{n} ({100 * held / n:.0f} %) | successful close within 5 s {fast}/{n} | '
          f'lift within 5 s {confirmed}/{n} ({len(lift)}/{held} timed) | '
          f'lift within 7 s {sum(t <= 7 for t in lift)}/{n}, max {maximum} | lift within 5 s and 0 N {clean}/{n} | '
          f'also no overlap and object impact < 30 N {low}/{n} | peak hand force {force} ({len(measured)}/{n} measured) | '
          f'peak object impact {impact} ({len(bumps)}/{n} measured) | closing times: {stats}')

    if n == 20:
        if issue:
            print(f'{name:10s} target not evaluated ({issue})')
            return
        print(f'{name:10s} target 17/20, majority lifted by 5 s, max ≤ 7 s, all hand peaks zero: '
              f'{"PASS" if target_met(rows) else "FAIL"}')


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        name, runs = arg.split('=')
        series = []
        for run in runs.split(','):
            with (R / f'{run}.jsonl').open() as f:
                rows = list(map(json.loads, f))
            path = R / f'{run}.json'
            series.append((json.loads(path.read_text()) if path.exists() else None, rows))
        trials = [r for _, rows in series for r in rows]
        report(name, trials, benchmark_issue(series) if len(trials) == 20 else None)
