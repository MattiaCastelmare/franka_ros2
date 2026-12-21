#!/usr/bin/env python3
"""Hard-constraint campaign: 3-way comparison videos per scenario (HOST orchestration; plan §9 change 4).
For each scenario: series (hc_metrics --series, container), annotation strip (strip_plots.py, container), then
compose3.py (host ffmpeg): full length at 1x, plus a short clip around the most significant encounter at 0.5x.
Requires the cells to be rendered first (render_set.sh).
usage: python3 -I make_videos.py <set name> <cfg> [<cfg> ...] [--seed 0] [--scen S1,M1,M2,M3] [--labels a,b,c]
"""
import csv, json, os, subprocess, sys

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EV = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/tppc_on_off_20261218')
RAW, OUT = os.path.join(EV, 'videos', 'raw'), os.path.join(EV, 'videos')
CR = '/home/user/tppc_on_off_20261218'
COL = ['#4fc3f7', '#66bb6a', '#ffca28', '#ff7043', '#ab47bc', '#26c6da']
vals = {sys.argv[i + 1] for i, a in enumerate(sys.argv[:-1]) if a.startswith('--')}
args = [a for a in sys.argv[1:] if not a.startswith('--') and a not in vals]
opt = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
name, cfgs = args[0], args[1:]
seed, scen = opt('--seed', '0'), opt('--scen', 'S1,M1').split(',')
labels = opt('--labels', ','.join(cfgs)).split(',')
mat = {(r['config'], r['scenario'], r['seed']): r for r in csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')))}


def dex(cmd):
    return subprocess.run(['docker', 'exec', 'franka_ros2', 'bash', '-lc', cmd], capture_output=True, text=True, check=True).stdout


def summary(m):
    s, t, c, q = m['safety'], m['tracking'], m['circumvention'], m['qp']
    return (f"gap {1e3 * s['min_gap']:.0f} mm  t<d {s['t_below']:.1f} s  contacts {s['contacts']}  on5 {100 * t['on_frac']:.0f}%  "
            f"prog {t['prog_ratio']:.2f}  circ {c['n_circumvention']}/{c['n_obstructing']}  "
            f"infeas {100 * q['math_infeasible_frac']:.0f}%  fallback {100 * (1 - q['full_frac']):.0f}%  TPPC {100 * (m.get('tppc', {}).get('active_frac') or 0):.0f}%")


os.makedirs(OUT, exist_ok=True)
made = []
for sk in scen:
    rows = [mat[(c, sk, seed)] for c in cfgs]
    cells = [dex(f"basename $(ls -d {CR}/cells/{r['cell']}_*)").strip() for r in rows]
    mets = [json.load(open(os.path.join(DOC, 'metrics', f"{r['exp_id']}.json"))) for r in rows]
    for c in cells:
        dex(f"cd /tmp; source /ros2_ws/install/setup.bash; mkdir -p {CR}/series {CR}/strips; "
            f"[ -s {CR}/series/{c}.npz ] || python3 -B {CR}/scripts/hc_metrics.py {CR}/cells/{c} --series {CR}/series/{c}.npz >/dev/null 2>&1")
    dur = min(m['duration_s'] for m in mets)
    # the most significant encounter: lowest truth clearance over the three runs, +-3 s around it
    best = min(((e['min_gap'], e['t0'], e['t1']) for m in mets for e in m.get('encounters', [])), default=None)
    wins = [('full', 0.0, dur, 1.0)]
    if best:
        # centre on the minimum-clearance time inside that encounter (series of the run that has it)
        tmin = None
        for c, m in zip(cells, mets):
            if any(e['min_gap'] == best[0] and e['t0'] == best[1] for e in m.get('encounters', [])):
                tmin = float(dex(f"cd /tmp; python3 -c \"import numpy as np; z=np.load('{CR}/series/{c}.npz'); t=z['t']; "
                                 f"w=(t>={best[1]})&(t<={best[2]}); print(t[w][np.argmin(z['gmin'][w])])\"").strip())
        a = max(0.0, (tmin or best[1]) - 3.0); b = min(dur, a + 6.0)
        wins.append(('clip', round(a, 1), round(b, 1), 0.5))
    for kind, a, b, sp in wins:
        strip = f'{CR}/strips/{name}_{sk}_{kind}.png'
        spec = ' '.join(f'"{l}|{col}|{CR}/series/{c}.npz"' for l, col, c in zip(labels, COL, cells))
        PW = int(os.environ.get('PANEL_W', '634'))
        dex(f"cd /tmp; python3 -B {CR}/scripts/strip_plots.py {strip} {PW * len(cfgs)} 560 {a} {b} {spec} >/dev/null")
        host_strip = os.path.join(RAW, os.path.basename(strip))
        subprocess.run(['docker', 'cp', '-q', f'franka_ros2:{strip}', host_strip], check=True)
        P = [dict(label=f'{l}  ({c.split("_")[0]})', raw=os.path.join(RAW, c), summary=summary(m), colour=col)
             for l, c, m, col in zip(labels, cells, mets, COL)]
        for p_, r_ in zip(P, rows):              # TPPC ON vs OFF: arrows of n̂ and t̂ (plan §8)
            npz = os.path.join(EV, 'analysis', f"{r_['exp_id']}.npz")
            if os.path.exists(npz):
                ov = os.path.join(RAW, f"ov_{r_['exp_id']}_{kind}.mov")
                subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'make_overlay.py'), npz,
                                os.path.join(DOC, 'analysis', 'camera_calib.json'), str(a), str(b), ov,
                                'applied' if r_['config'] == 'T' else 'shadow'], check=True, capture_output=True)
                p_['overlay'] = ov
        title = (f'{sk} seed {seed}: ' + '  |  '.join(labels) + f'   —   sim t {a:g}–{b:g} s, '
                 + ('real time' if sp == 1 else f'{1 / sp:g}x slower') + '   (strip: clearance vs d_safe 0.10 m, path error, '
                 'progress, TPPC weight, QP)')
        out = os.path.join(OUT, f'{name}_{sk}_{kind}.mp4')
        subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'compose3.py'), out, title, str(a), str(b),
                        str(sp), host_strip, json.dumps(P)], check=True)
        made.append(out)
        print(out, flush=True)
json.dump(made, open(os.path.join(OUT, f'{name}_made.json'), 'w'), indent=1)
