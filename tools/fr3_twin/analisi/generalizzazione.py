"""Frozen FR3 evaluation. Run from the repo root, after the 20-offer qualification."""
import argparse
import csv
import hashlib
import json
import math
import os
import re
import statistics
import subprocess
from collections import defaultdict
from pathlib import Path

from obiettivo import R, benchmark_issue, held_times, target_met

ROOT = R.parent
SIX = 'mouse,box,can,cube,ball,cup'
GROUPS = {
    'a': SIX,
    'b': 'screwdriver,pen,hammer,watch,bottle,banana_lab,mouse_lab,phone_lab,tape_lab',
    'c-palmo': 'u_remote,u_jar,u_glue,u_sponge,u_bowl,u_smallball,u_pillbox,u_brick,u_flashlight,'
               'w_stapler,w_lighter,w_glass,w_deodorant,w_wallet,w_dice,w_tee,z_coaster,z_soap,z_puck,z_ball_big,z_charger',
    'c-pinch': 'u_spoon,u_toothbrush,w_pencil,w_ruler,z_chopstick,z_spatula,z_key',
    'c-pugno': 'u_wrench,u_tube,u_spray,w_brush,w_slimcan,w_corkscrew,w_roller,z_mallet,z_bottle_small,z_flashlight2,z_ladle,z_tube_wide',
}
MODES = {'c-palmo': 'palm', 'c-pinch': 'pinch', 'c-pugno': 'fist'}


def trials(label, seed, objects, mode=None):
    meta = json.loads((R / f'{label}.json').read_text())
    rows = list(map(json.loads, (R / f'{label}.jsonl').read_text().splitlines()))
    expected = [(obj, side) for side in ('r', 'l') for obj in objects.split(',')]
    if (int(meta['seed']) != seed or meta['env'].get('GRASP_SIM_LOCKSTEP') != '1'
            or [(r['object'], r['hand_side']) for r in rows] != expected
            or (mode and any(r['offer'] != mode for r in rows))):
        raise ValueError(f'{label} unexpected scenarios')
    if any((r['success'] and held_times(r)[1] is None)
           or any(not math.isfinite(r[k]) or r[k] < 0 for k in ('hand_force_max_n', 'bump_n')) for r in rows):
        raise ValueError(f'{label} missing measurements')
    return meta, rows


def qualify(prefix, require_target=True):
    runs = [trials(f'{prefix}_{s}', s, objects)
            for s, objects in enumerate(('mouse,box,can,cube', SIX))]
    issue = benchmark_issue(runs)
    if issue:
        raise ValueError(issue)
    # 19/12: the offers presented to the robot (GRASP_SIM_PRESENT=1, the left hand turned to the receiver) are a new scenario:
    # every variant on it is compared with its first reference run (FR3t7p01)
    refs = ('FR3t7p01_0', 'FR3t7p01_1') if os.environ.get('GRASP_SIM_PRESENT') == '1' else ('FR3view245', 'FR3viewB245')
    if os.environ.get('TEMPO7_SCEN'):   # 19/12: another offer scenario (PREFIX:VERSION of its first run), e.g. the turned person
        refs = tuple(f"{os.environ['TEMPO7_SCEN'].split(':')[0]}_{k}" for k in (0, 1))
    for (_, rows), ref in zip(runs, refs):
        baseline = list(map(json.loads, (R / f'{ref}.jsonl').read_text().splitlines()))
        for a, b in zip(rows, baseline, strict=True):
            if any(a[k] != b[k] for k in ('key', 'palm', 'give', 'offer', 'hand_side', 'yaw_deg', 'tilt_deg', 'pose')):
                raise ValueError('scenario changed')
    if require_target and not target_met(runs[0][1] + runs[1][1]):
        raise ValueError('20-offer target not met')
    return runs


def band(ratio):
    if ratio > .9:
        return '>90%'
    if ratio >= .7:
        return '70–90%'
    return '50–70%' if ratio >= .5 else '<50%'


def failure(row):
    outcome = row['outcome'].split(' (aborts:')[0]
    if row['success']:
        return 'tempo' if held_times(row)[1] > 7 else ''
    if outcome == 'dropped':
        return 'caduta'
    if row['hand_force_max_n'] > 0 or any(
            a.startswith(('touch ', 'contact ', 'external force during closing', 'the fingers met the hand'))
            for a in row.get('aborts', [])):
        return 'contatto'
    if (outcome.startswith('no grasp in') and row.get('grasps', 0)) or (
            outcome == 'grasp not confirmed before lift' and 'no confirmation from the Franka Hand' in row.get('aborts', [])):
        return 'tempo'
    return 'presa non trovata'


def minimum_holds(n):
    """Minimum whole number of holds for the 80% floor in each group."""
    return (4 * n + 4) // 5


def report(groups, out):
    lines = ['# Generalizzazione FR3', '', '| Gruppo | Tenute | ≤5 s | ≤7 s | Max s | Mediana s | Mano N | Oggetto N |',
             '|---|---:|---:|---:|---:|---:|---:|---:|']
    objects = defaultdict(list)
    with (out / 'offerte.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['gruppo', 'seme', 'oggetto', 'mano', 'tenuta', 'chiusura_s', 'sollevamento_s',
                         'picco_mano_N', 'urto_oggetto_N', 'categoria', 'esito', 'serie'])
        total = []
        for group, series in groups.items():
            rows = []
            for meta, records in series:
                for r in records:
                    objects[r['object']].append(r['success'])
                    rows.append(r)
                    writer.writerow([group, meta['seed'], r['object'], r['hand_side'], int(r['success']),
                                     *held_times(r), r['hand_force_max_n'], r['bump_n'], failure(r),
                                     r['outcome'], meta['label']])
            total += rows
            if rows:
                lines.append(stats(group, rows))
        if total:
            lines.append(stats('Totale', total))
    if groups.keys() == GROUPS.keys() and len(total) == 146:
        lines += ['', '## Minimo dell’80% per gruppo', '',
                  '| Gruppo | Tenute | Percentuale | Minimo | Mancano | Tenute per seme |',
                  '|---|---:|---:|---:|---:|---|']
        for group, series in groups.items():
            n = sum(len(rows) for _, rows in series)
            held = sum(r['success'] for _, rows in series for r in rows)
            goal = minimum_holds(n)
            seeds = ', '.join(f"seme {m['seed']} → {sum(r['success'] for r in rows)}/{len(rows)}" for m, rows in series)
            lines.append(f'| {group} | {held}/{n} | {100 * held / n:.1f}% | {goal} | {max(0, goal - held)} | {seeds} |')
    lines += ['', '## Percentuali di tenuta per oggetto', '']
    for name in ('>90%', '70–90%', '50–70%', '<50%'):
        items = [f'{o} {sum(v)}/{len(v)} ({100*sum(v)/len(v):g}%)' for o, v in objects.items() if band(sum(v)/len(v)) == name]
        lines.append(f'- **{name}** ' + (', '.join(items) or '—'))
    lines += ['', '## Fallimenti e ritardi', '',
              '| Gruppo | Seme | Oggetto | Lato | Categoria | Esito registrato | Mano N |',
              '|---|---:|---|---|---|---|---:|']
    for group, series in groups.items():
        for meta, records in series:
            for r in records:
                why = failure(r)
                if why or r['hand_force_max_n'] > 0:
                    detail = f"tenuta a {held_times(r)[1]:.3f} s" if r['success'] else r['outcome'].split(' (aborts:')[0]
                    lines.append(f"| {group} | {meta['seed']} | {r['object']} | {r['hand_side']} | {why or 'contatto'} | {detail} | {r['hand_force_max_n']:.5g} |")
    lines += ['', 'I tempi comprendono i tentativi dalla prima offerta. Le tenute oltre 7 s restano nel conteggio.',
              'La categoria riassume i segnali del registro. Un contatto osservato non prova da solo la causa del fallimento.',
              'La forza diretta non misura la spinta trasmessa alla mano attraverso l’oggetto.']
    (out / 'risultati.md').write_text('\n'.join(lines) + '\n')


def stats(group, rows):
    times = [held_times(r)[1] for r in rows if r['success']]
    times_text = f'{max(times):.3f} | {statistics.median(times):.3f}' if times else '— | —'
    return (f'| {group} | {len(times)}/{len(rows)} | {sum(t <= 5 for t in times)} | {sum(t <= 7 for t in times)} | '
            f"{times_text} | {max(r['hand_force_max_n'] for r in rows):.6g} | {max(r['bump_n'] for r in rows):.1f} |")


def fingerprint():
    files = [ROOT / 'tools/fr3_twin/gemello.sh', ROOT / 'tools/fr3_twin/simula.py']
    for folder in ('grasp_sim', 'gemello', 'franka_experiments/franka_experiments', 'franka_thales_experiments'):
        files += [p for p in (ROOT / folder).rglob('*') if p.suffix in ('.py', '.yaml', '.sh') and p.is_file()]
    files += list((ROOT / 'franka_experiments/models/rl_grasp').glob('gq5d7/gq5_*.pt'))
    files.append(ROOT / 'franka_experiments/models/rl_grasp/policy_mm9.pt')
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(files)}


def run(prefix, version, evaluate=False):
    if not all(re.fullmatch(r'[A-Za-z0-9_-]+', k) for k in (prefix, version)):
        raise ValueError('invalid label')
    qualified = qualify(prefix, require_target=not evaluate)
    out = R / 'tempo7' / version
    out.mkdir(parents=True, exist_ok=True)
    frozen = out / 'profilo.json'
    keys = ('FR3_PROFILE', 'BRAIN_PLUS', 'POSE_PLUS', 'GRASP_SIM_GRASP_FORCE_N')
    profile = dict(prefix=prefix, options={k: os.environ.get(k, '') for k in keys},
                   env=qualified[0][0]['env'], hashes=fingerprint(), groups=GROUPS)
    if frozen.exists():
        if json.loads(frozen.read_text()) != profile:
            raise ValueError('profile changed, use a new version')
    else:
        frozen.write_text(json.dumps(profile, indent=2))
    reference = qualified[0][1] + qualified[1][1]
    result = 'PASS' if target_met(reference) else 'FAIL'
    (out / 'riferimento.md').write_text(
        f'# {prefix} · {version}\n\nObiettivo originale con massimo di 7 s — {result}\n\n'
        '| Serie | Tenute | ≤5 s | ≤7 s | Max s | Mediana s | Mano N | Oggetto N |\n'
        '|---|---:|---:|---:|---:|---:|---:|---:|\n' + stats('Riferimento', reference) + '\n')
    groups = defaultdict(list)
    for group, objects in GROUPS.items():
        for seed in (range(2, 6) if group == 'a' else [0]):
            if fingerprint() != profile['hashes']:
                raise ValueError('profile changed')
            label = f'FR3t7_{version}_{group}_{seed}'
            if not (R / f'{label}.json').exists():
                if (R / f'{label}.log').exists():
                    raise ValueError(f'{label} incomplete')
                env = dict(os.environ, OGGETTI=objects, TIMEOUT_S='7200')
                subprocess.run([ROOT / 'tools/fr3_twin/gemello.sh', label, str(seed), '92'], env=env, check=True)
            data = trials(label, seed, objects, MODES.get(group))
            issue = benchmark_issue([qualified[0], data])
            if issue or fingerprint() != profile['hashes']:
                raise ValueError(issue or 'profile changed')
            groups[group].append(data)
            report(groups, out)
            print(stats(group, data[1]), flush=True)
    return groups


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix')
    parser.add_argument('version')
    parser.add_argument('--evaluate', action='store_true',
                        help='Evaluate a frozen candidate independently of the strict 20-offer verdict.')
    run(**vars(parser.parse_args()))
