#!/usr/bin/env python3
"""TPPC final campaign (copy of the unified campaign's script; A/R/P, four scenarios, side-neutral summary): synchronised N-panel comparison videos (HOST orchestration; plan §8).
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
EV = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/tppc_final_20261219')
RAW, OUT = os.path.join(EV, 'videos', 'raw'), os.path.join(EV, 'videos')
CR = '/home/user/tppc_final_20261219'
COL = {'A': '#4fc3f7', 'R': '#ffca28', 'P': '#ab47bc'}
LAB = {'A': 'A  HOCBF only', 'R': 'R  v3, reactive activation', 'P': 'P  v3, predictive activation'}
SCN = {'S1': 'pentagon_on_path, static ball', 'M1': 'pentagon_lateral_osc, moving ball 0.38 m/s',
       'M2': 'pentagon_lateral_osc_fast, moving ball 0.75 m/s', 'X1': 'pentagon_on_path_box, static box'}
vals = {sys.argv[i + 1] for i, a in enumerate(sys.argv[:-1]) if a.startswith('--') and a != '--noarrows'}
args = [a for a in sys.argv[1:] if not a.startswith('--') and a not in vals]
opt = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
name, cfgs = args[0], args[1:]
scen = opt('--scen', 'S1,M1,M2,X1').split(',')
GRID = int(opt('--grid', '0')) or len(cfgs)
PW = int(opt('--pw', '634'))
arrows = '--noarrows' not in sys.argv
mat = {(r['config'], r['scenario']): r for r in csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')))}


def dex(cmd):
    return subprocess.run(['docker', 'exec', 'franka_ros2', 'bash', '-lc', cmd], capture_output=True, text=True,
                          check=True).stdout


def cell_of(r):
    """(container cell dir, cell name) of a matrix row (reused cells were copied into this campaign's cells/)."""
    aid, base = r['cell'], CR
    d = dex(f'ls -d {base}/cells/{aid}_* | head -1').strip()
    return d, os.path.basename(d)


def summary(m, exp_id):
    s, t, q = m['safety'], m['tracking'], m['qp']
    pp = os.path.join(DOC, 'analysis', f'{exp_id}_passage.json')
    cls = [e['cls'] for e in json.load(open(pp))] if os.path.exists(pp) else []
    npass = sum(c_.startswith('passage') for c_ in cls)
    return (f"gap {1e3 * s['min_gap']:.0f} mm  t<d {s['t_below']:.2f} s  contour {100 * t['cont_rms']:.1f} cm  "
            f"on5 {100 * t['on_frac']:.0f}%  passed {npass}/{len(cls)}  blocked {cls.count('blocked')}  "
            f"QP {m['qp_hz']:.0f} Hz  fb {100 * (1 - q['full_frac']):.0f}%")


ANP = {'A': '_tppc', 'R': '_circ', 'P': '_circ'}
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
            circ = f"{CR}/analysis/{r['exp_id']}_circ.npz" if r['config'] in ('R', 'P') else '-'
            spec.append(f'"{r["config"]}|{COL[r["config"]]}|{CR}/series/{c}.npz|{circ}"')
        SH = int(os.environ.get('STRIP_H', '620'))
        dex(f"cd /tmp; python3 -B {CR}/scripts/strip_tppc.py {strip} {PW * GRID} {SH} {a} {b} {' '.join(spec)} >/dev/null")
        host_strip = os.path.join(RAW, os.path.basename(strip))
        subprocess.run(['docker', 'cp', '-q', f'franka_ros2:{strip}', host_strip], check=True)
        P = []
        for r, (d, c), m in zip(rows, cl, mets):
            tag = f"{r['exp_id']}: recording rerun, own numbers" if r['phase'] == 'V' else r['exp_id']
            p = dict(label=f"{LAB[r['config']]}  ({tag})", raw=os.path.join(RAW, c), summary=summary(m, r['exp_id']),
                     colour=COL[r['config']])
            npz = os.path.join(DOC, 'analysis', f"{r['exp_id']}{ANP.get(r['config'], '')}.npz")
            if arrows and r['config'] in ANP and os.path.exists(npz):
                ov = os.path.join(RAW, f"ov_{r['exp_id']}_{a:g}_{b:g}.mov")
                if not os.path.exists(ov):
                    subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'make_overlay.py'), npz,
                                    os.path.join(DOC, 'analysis', 'camera_calib.json'), str(a), str(b), ov,
                                    'shadow' if r['config'] == 'A' else 'applied'], check=True, capture_output=True)
                p['overlay'] = ov
            P.append(p)
        title = (f'{sk} ({SCN[sk]}) seed 0, REF_TPPC_NO_LINK_SPEED (link speed cap off)  —  sim t {a:g}–{b:g} s, '
                 + ('real time' if sp == 1 else f'{1 / sp:g}x slower')
                 + '  —  strip: clearance vs d_safe, path error, progress, TPPC w, v_t, circ. residual, QP/fallback')
        out = os.path.join(OUT, f'{name}_{sk}_{kind}.mp4')
        env = dict(os.environ, PANEL_W=str(PW), GRID_COLS=str(GRID), STRIP_H=str(SH))
        subprocess.run(['python3', '-I', os.path.join(os.path.dirname(__file__), 'compose3.py'), out, title, str(a),
                        str(b), str(sp), host_strip, json.dumps(P)], check=True, env=env)
        made.append(out)
        print(out, flush=True)
json.dump(made, open(os.path.join(OUT, f'{name}_made.json'), 'w'), indent=1)
