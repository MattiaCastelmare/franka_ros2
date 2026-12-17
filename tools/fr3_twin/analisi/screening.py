"""One FR3 candidate, two reference seeds and a separate seed for paired development trials."""
import argparse
import fcntl
import json
import os
import re
import shutil
import subprocess

from generalizzazione import GROUPS, ROOT, SIX, fingerprint, qualify, report, run, stats, trials
from obiettivo import R, benchmark_issue, held_times

FOUR = 'mouse,box,can,cube'
# Two hands for each object. Score the first 45 and retain the extra left
# offer for the paired check. Seed 6 is outside the 146-offer evaluation.
SCREEN = {0: FOUR, 1: SIX, 6: GROUPS['b'] + ',' + FOUR}


def meets_limits(rows, expected, tolerance=False, *, occasional=False):
    """Always check held, majority and contact. Keep each timing rule distinct."""
    limit = max(1, round(expected / 50)) if occasional else int(tolerance)
    maximum = float('inf') if occasional else (7.295 if tolerance else 7.)
    lifts = [held_times(r)[1] for r in rows if r['success']]
    return (len(rows) == expected and 100 * len(lifts) >= 85 * expected
            and all(r.get('hand_force_max_n') == 0 for r in rows)
            and all(t is not None and t <= maximum for t in lifts)
            and sum(t > 7 for t in lifts) <= limit
            and sum(t <= 5 for t in lifts) * 2 > len(lifts))


def verdict(rows, expected):
    if meets_limits(rows, expected):
        return 'PASS'
    if meets_limits(rows, expected, True):
        return 'TOLLERANZA'
    return 'TOLLERANZA_1_SU_50' if meets_limits(rows, expected, occasional=True) else 'FAIL'


def screen(prefix, version):
    if not all(re.fullmatch(r'[A-Za-z0-9_-]+', k) for k in (prefix, version)):
        raise ValueError('invalid label')
    if os.environ.get('FR3_PROFILE') != 'seconda_vista':
        raise ValueError('set FR3_PROFILE=seconda_vista')
    out = R / 'tempo7' / version / 'screening'
    out.mkdir(parents=True, exist_ok=True)
    spec = out / 'parametri.json'
    options = {k: v for k, v in os.environ.items() if k.startswith('GRASP_SIM_')
               or k in ('FR3_PROFILE', 'BRAIN_PLUS', 'POSE_PLUS', 'REAL_MASK', 'LAUNCH_EXTRA')}
    frozen = dict(prefix=prefix, options=options, hashes=fingerprint())
    if not spec.exists():
        spec.write_text(json.dumps(frozen, indent=2))
    if json.loads(spec.read_text()) != frozen:
        raise ValueError('settings changed, new version required')
    series = []
    for seed, objects in SCREEN.items():
        name = f'{prefix}_{seed}'
        if not (R / f'{name}.json').exists():
            if (R / f'{name}.log').exists() or fingerprint() != frozen['hashes']:
                raise ValueError(f'check incomplete run or changed settings for {name}')
            if shutil.disk_usage(R).free < 2 * 1024**3:
                raise OSError('less than 2 GiB available for logs and videos')
            env = dict(os.environ, OGGETTI=objects, TIMEOUT_S='7200')
            subprocess.run([ROOT / 'tools/fr3_twin/gemello.sh', name, str(seed), '92'], env=env, check=True)
        meta, rows = trials(name, seed, objects)
        series.append((meta, rows))
        issue = benchmark_issue(series)
        if issue or fingerprint() != frozen['hashes']:
            raise ValueError(issue or 'sources changed during screening')
        print(stats(name, rows), flush=True)
    qualify(prefix, require_target=False)
    report({'riferimento': series[:2], 'aggiuntive': series[2:]}, out)
    rows = [r for _, data in series for r in data]
    lines = ['| Offerte | Tenute | ≤5 s | ≤7 s | Max s | Mediana s | Mano N | Oggetto N | Esito |',
             '|---|---:|---:|---:|---:|---:|---:|---:|---|']
    for n in (20, 45, 46):
        lines.append(stats(n, rows[:n]) + f' {verdict(rows[:n], n)} |')
    table = '\n'.join(lines) + '\n'
    (out / 'verifica.md').write_text(table)
    print(table, flush=True)
    if all(meets_limits(rows[:n], n, occasional=True) for n in (20, 45, 46)):
        run(prefix, version, evaluate=True)
        full = []
        for group, objects in GROUPS.items():
            for seed in range(2, 6) if group == 'a' else [0]:
                full.extend(trials(f'FR3t7_{version}_{group}_{seed}', seed, objects)[1])
        print('146', verdict(full, 146), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix')
    parser.add_argument('version')
    args = parser.parse_args()
    base = R / 'tempo7'
    base.mkdir(exist_ok=True, parents=True)
    with (base / 'lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        screen(args.prefix, args.version)
