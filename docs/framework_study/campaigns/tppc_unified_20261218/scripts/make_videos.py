#!/usr/bin/env python3
"""TPPC unified campaign: synchronised N-panel comparison videos (HOST orchestration; plan §8).
For each scenario: series (hc_metrics --series, container), the 7-row annotation strip (strip_tppc.py, container),
optional arrow overlays (make_overlay.py: control point, n̂, t̂·w, task direction; from the per-tick analysis npz of
B / V0 / V3 / V4 / V5), then compose3.py (host ffmpeg): full length at 1x, plus a clip at 0.5x around the most
significant encounter (lowest truth clearance over the compared runs, or --clip a,b).
Requires the cells rendered first (render_set.sh) and the analysis npz pulled to analysis/ (for the arrows).
usage: python3 -I make_videos.py <set name> <cfg> [<cfg> ...] [--scen S1,M1] [--grid 4] [--pw 480] [--clip a,b]
       [--noarrows]
"""
import csv, json, os, subprocess, sys

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EV = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/tppc_unified_20261218')
RAW, OUT = os.path.join(EV, 'videos', 'raw'), os.path.join(EV, 'videos')
CR = '/home/user/tppc_unified_20261218'
LS = '/home/user/link_speed_20261218'                  # the reused V0 cells (L01, L02)
COL = {'B': '#4fc3f7', 'V0': '#66bb6a', 'V1': '#ffca28', 'V2': '#ff7043', 'V3': '#ab47bc', 'V4': '#c0ca33',
       'V5': '#f06292'}
LAB = {'B': 'B  HOCBF only', 'V0': 'V0  v0 external bias', 'V1': 'V1  v0 + v1 lexicographic row',
       'V2': 'V2  v1 + v2 rollout (QP < 97 Hz)', 'V3': 'V3  v3 circulation row', 'V4': 'V4  v4 circulation objective',
       'V5': 'V5  v5 task-aware row'}
vals = {sys.argv[i + 1] for i, a in enumerate(sys.argv[:-1]) if a.startswith('--') and a != '--noarrows'}
args = [a for a in sys.argv[1:] if not a.startswith('--') and a not in vals]
opt = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
name, cfgs = args[0], args[1:]
scen = opt('--scen', 'S1,M1').split(',')
GRID = int(opt('--grid', '0')) or len(cfgs)
PW = int(opt('--pw', '634'))
arrows = '--noarrows' not in sys.argv
mat = {(r['config'], r['scenario']): r for r in csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')))}


def dex(cmd):
    return subprocess.run(['docker', 'exec', 'franka_ros2', 'bash', '-lc', cmd], capture_output=True, text=True,
                          check=True).stdout


def cell_of(r):
    """(container cell dir, cell name) of a matrix row; V0 rows point at the reused link-speed cells."""
    if r['config'] == 'V0':
        aid = 'L01' if r['scenario'] == 'S1' else 'L02'
        base = LS
    else:
        aid, base = r['cell'], CR
    d = dex(f'ls -d {base}/cells/{aid}_* | head -1').strip()
    return d, os.path.basename(d)


def summary(m):
    s, t, c, q = m['safety'], m['tracking'], m['circumvention'], m['qp']
    return (f"gap {1e3 * s['min_gap']:.0f} mm  t<d {s['t_below']:.2f} s  on5 {100 * t['on_frac']:.0f}%  "
            f"prog {t['prog_ratio']:.2f}  circ {c['n_circumvention']}/{c['n_obstructing']}  "
            f"QP {m['qp_hz']:.0f} Hz  fb {100 * (1 - q['full_frac']):.0f}%")


ANP = {'B': '_tppc', 'V0': '_tppc', 'V3': '_circ', 'V4': '_circ', 'V5': '_circ'}
os.makedirs(OUT, exist_ok=True)
made = []
for sk in scen:
    rows = [mat[(c, sk)] for c in cfgs]
    cl = [cell_of(r) for r in rows]
    mets = [json.load(open(os.path.join(DOC, 'metrics', f"{r['exp_id']}.json"))) for r in rows]
    for (d, c) in cl:
        dex(f"cd /tmp; source /ros2_ws/install/setup.bash; mkdir -p {CR}/series {CR}/strips; "
            f"[ -s {CR}/series/{c}.npz ] || python3 -B {CR}/scripts/hc_metrics.py {d} --series {CR}/series/{c}.npz >/dev/null 2>&1")
    dur = min(m['duration_s'] for m in mets)
    wins = [('full', 0.0, dur, 1.0)]
    if '--clip' in sys.argv:
        a, b = map(float, opt('--clip', '').split(','))
        wins.append(('clip', a, b, 0.5))
    else:
        best = min(((e['min_gap'], e['t0'], e['t1'], i) for i, m in enumerate(mets) for e in m.get('encounters', [])),
                   default=None)
        if best:
            c = cl[best[3]][1]
            tmin = float(dex(f"cd /tmp; python3 -c \"import numpy as np; z=np.load('{CR}/series/{c}.npz'); t=z['t']; "
                             f"w=(t>={best[1]})&(t<={best[2]}); print(t[w][np.argmin(z['gmin'][w])])\"").strip())
            a = max(0.0, tmin - 3.0); b = min(dur, a + 6.0)
            wins.append(('clip', round(a, 1), round(b, 1), 0.5))
    for kind, a, b, sp in wins:
        strip = f'{CR}/strips/{name}_{sk}_{kind}.png'
        spec = []
        for r, (d, c) in zip(rows, cl):
            circ = f"{CR}/analysis/{r['exp_id']}_circ.npz" if r['config'] in ('V3', 'V4', 'V5') else '-'
            spec.append(f'"{r["config"]}|{COL[r["config"]]}|{CR}/series/{c}.npz|{circ}"')
        SH = int(os.environ.get('STRIP_H', '620'))
        dex(f"cd /tmp; python3 -B {CR}/scripts/strip_tppc.py {strip} {PW * GRID} {SH} {a} {b} {' '.join(spec)} >/dev/null")
        host_strip = os.path.join(RAW, os.path.basename(strip))
        subprocess.run(['docker', 'cp', '-q', f'franka_ros2:{strip}', host_strip], check=True)
        P = []
        for r, (d, c), m in zip(rows, cl, mets):
            p = dict(label=f"{LAB[r['config']]}  ({r['exp_id']})", raw=os.path.join(RAW, c), summary=summary(m),
                     colour=COL[r['config']])
            npz = os.path.join(DOC, 'analysis', f"{r['exp_id']}{ANP.get(r['config'], '')}.npz")
            if arrows and r['config'] in ANP and os.path.exists(npz):
                ov = os.path.join(RAW, f"ov_{r['exp_id']}_{a:g}_{b:g}.mov")
                if not os.path.exists(ov):
                    subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'make_overlay.py'), npz,
                                    os.path.join(DOC, 'analysis', 'camera_calib.json'), str(a), str(b), ov,
                                    'shadow' if r['config'] == 'B' else 'applied'], check=True, capture_output=True)
                p['overlay'] = ov
            P.append(p)
        title = (f'{sk} ({"pentagon_on_path, static" if sk == "S1" else "pentagon_lateral_osc, moving"}) seed 0, '
                 f'LINK SPEED CAP OFF (REF_TPPC_NO_LINK_SPEED)  —  sim t {a:g}–{b:g} s, '
                 + ('real time' if sp == 1 else f'{1 / sp:g}x slower')
                 + '  —  strip: clearance vs d_safe, path error, progress, TPPC w, v_t, circ. residual, QP/fallback')
        out = os.path.join(OUT, f'{name}_{sk}_{kind}.mp4')
        env = dict(os.environ, PANEL_W=str(PW), GRID_COLS=str(GRID), STRIP_H=str(SH))
        subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'compose3.py'), out, title, str(a),
                        str(b), str(sp), host_strip, json.dumps(P)], check=True, env=env)
        made.append(out)
        print(out, flush=True)
json.dump(made, open(os.path.join(OUT, f'{name}_made.json'), 'w'), indent=1)
