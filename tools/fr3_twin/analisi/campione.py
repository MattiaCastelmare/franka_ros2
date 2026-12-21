"""Paired, stratified audit of a frozen FR3 profile. Never use holdouts for tuning."""
import argparse
import fcntl
import json
import os
import random
import re
import shutil
import subprocess
from collections import defaultdict

from generalizzazione import GROUPS, MODES, R, ROOT, benchmark_issue, fingerprint, report, stats, trials


def sample_plan():
    """Draw 24 of 73 pairs, preserving the original order within each run."""
    rng = random.Random(20261218)
    six = GROUPS['a'].split(',')
    order = rng.sample(six, len(six))
    # Every reference object once, two random repeats on a different seed.
    for seed, pair in enumerate([order[:2], order[2:4], order[4:], order[:2]], 2):
        yield 'a', seed, ','.join(o for o in six if o in pair)
    for group, n in [('b', 3), ('c-palmo', 7), ('c-pinch', 2), ('c-pugno', 4)]:
        objects = GROUPS[group].split(',')
        chosen = rng.sample(objects, n)
        yield group, 0, ','.join(o for o in objects if o in chosen)


def audit(version, *, simulate=False):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', version):
        raise ValueError('invalid label')
    base = R / 'tempo7' / version
    out = base / ('campione48' if simulate else 'estratto48')
    out.mkdir(exist_ok=True)
    spec = json.loads((base / 'screening/parametri.json').read_text())
    plan = list(sample_plan())
    path = out / 'piano.json'
    frozen = json.dumps(dict(plan=plan, profile=spec), indent=2)
    if path.exists() and path.read_text() != frozen:
        raise ValueError('sample or profile changed')
    if not path.exists():
        path.write_text(frozen)
    groups = defaultdict(list)
    series = []
    if simulate:
        series.append(trials(spec['prefix'] + '_0', 0, 'mouse,box,can,cube'))
    for group, seed, objects in plan:
        full_label = f'FR3t7_{version}_{group}_{seed}'
        if simulate:
            if fingerprint() != spec['hashes']:
                raise ValueError('sources differ from frozen profile')
            label = f'FR3t7_{version}_48_{group}_{seed}'
            if not (R / f'{label}.json').exists():
                if (R / f'{label}.log').exists() or shutil.disk_usage(R).free < 1024**3:
                    raise ValueError(f'check previous run or disk space for {label}')
                env = {k: v for k, v in os.environ.items() if not k.startswith('GRASP_SIM_')
                       and k not in ('REAL_MASK', 'LAUNCH_EXTRA', 'BRAIN_PLUS', 'POSE_PLUS', 'FR3_PROFILE')}
                env.update(spec['options'], OGGETTI=objects, TIMEOUT_S='7200')
                subprocess.run([ROOT / 'tools/fr3_twin/gemello.sh', label, str(seed), '92'], env=env, check=True)
            data = trials(label, seed, objects, MODES.get(group))
            if fingerprint() != spec['hashes']:
                raise ValueError('sources changed during audit')
            # Only compare scenario metadata with the original 146 offers.
            reference = R / f'FR3t7_v75CE_{group}_{seed}.jsonl'
            if os.environ.get('GRASP_SIM_PRESENT') == '1' or spec['options'].get('GRASP_SIM_PRESENT') == '1':
                # 19/12: the offers presented to the robot are a new scenario: compared with its first sample run (v142PRES)
                reference = R / f'FR3t7_v142PRES_48_{group}_{seed}.jsonl'
            if os.environ.get('TEMPO7_SCEN'):
                reference = R / f"FR3t7_{os.environ['TEMPO7_SCEN'].split(':')[1]}_48_{group}_{seed}.jsonl"
            original = [row for row in map(json.loads, reference.read_text().splitlines()) if row['object'] in objects.split(',')]
            for a, b in zip(data[1], original, strict=True):
                if any(a[k] != b[k] for k in ('key', 'palm', 'give', 'offer', 'hand_side', 'yaw_deg', 'tilt_deg', 'pose')):
                    raise ValueError(f'{label} scenario changed')
        else:
            data = trials(full_label, seed, GROUPS[group], MODES.get(group))
        series.append(data)
        issue = benchmark_issue(series)
        if issue:
            raise ValueError(issue)
        meta, rows = data
        subset = [r for r in rows if r['object'] in objects.split(',')]
        groups[group].append((meta, subset))
        print(stats(f'{group} {seed}', subset), flush=True)
    report(groups, out)
    return groups


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version')
    parser.add_argument('--simulate', action='store_true', help='Run a fresh audit from the frozen screening profile')
    args = parser.parse_args()
    if args.simulate:
        with (R / 'tempo7/lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            audit(args.version, simulate=True)
    else:
        audit(args.version)
