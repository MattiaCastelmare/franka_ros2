#!/usr/bin/env python3
"""Hard-constraint campaign: Markdown tables for the report (HOST). Reads EXPERIMENT_MATRIX.csv, RESULTS.csv and
analysis/ (rank.py output). Writes analysis/tables.md (A configuration matrix, B per-cell results, C aggregated
comparison, effects, interactions). The narrative report (REPORT.md) cites these tables; nothing here interprets.
usage: python3 -I make_tables.py [--seeds 0]
"""
import csv, json, os, sys

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AN = os.path.join(DOC, 'analysis')
SCEN = ['S1', 'M1', 'M2', 'M3']
seeds = set(sys.argv[sys.argv.index('--seeds') + 1].split(',')) if '--seeds' in sys.argv else {'0'}


def f(x, nd=3):
    if x in (None, '', 'None', 'nan'):
        return '–'
    try:
        v = float(x)
    except ValueError:
        return str(x)
    if v != v:
        return '–'
    return f'{v:.{nd}f}' if abs(v) < 1000 else f'{v:.0f}'


def on(cfg, d):
    if cfg == 'A0':
        return 'soft'
    return '·' if d in cfg[1:] else 'H'


rows = list(csv.DictReader(open(os.path.join(DOC, 'RESULTS.csv'))))
res = {(r['config'], r['scenario'], r['seed']): r for r in rows}
confs = list(csv.DictReader(open(os.path.join(AN, 'configs.csv'))))
cells = {(c['config'], c['scenario'], c['seed']): c for c in csv.DictReader(open(os.path.join(AN, 'cells.csv')))}
rk = json.load(open(os.path.join(AN, 'ranking.json')))
out = []
w = out.append

w('## A. Configuration matrix\n')
w('H = hard row/bound present, · = removed, soft = shipped REF (soft HOCBF slack, repaired box). The four HOCBF '
  'families (obstacle, self-collision, joint limits, singularity) are present in every configuration: soft in A0, '
  'hard (slack upper bound 0) in every H configuration.\n')
w('| config | HOCBF ×4 | Link Speed Cap | Accel Bounds | Velocity Envelope | Position Braking | Slew Rate | families enabled (of 5) |')
w('|---|---|---|---|---|---|---|---|')
order = sorted({c['config'] for c in confs}, key=lambda c: (c != 'A0', c != 'H0', len(c), c))
for c in order:
    hb = 'soft' if c == 'A0' else 'hard'
    w(f"| {c} | {hb} | " + ' | '.join(on(c, d) for d in '12345') + f" | {5 if c in ('A0', 'H0') else 6 - len(c)} |")

w('\n## B. Per-experiment results (primary metrics + key diagnostics)\n')
w('gap = min truth clearance [m]; t<d = time below d_safe [s]; ∫viol [m·s]; cont = contacts; contour RMS / track RMS '
  '[m]; on5 = fraction within 5 cm; prog = forward on-path progress / reference advance; cov = coverage; enc = '
  'obstructing encounters, then circ/stop/retreat/shortcut/unsafe counts; tan = tangential share; QP = full-solve '
  'fraction; inf = primal infeasible fraction; num = numerical failure fraction; fb max = longest fallback [s]; '
  'gate = failed safety items.\n')
w('| exp | config | scen | seed | gate | gap | t<d | ∫viol | cont | sc min | σ min | contour | track | on5 | prog | cov | '
  'rejoin | enc | c/s/r/sh/u | tan | QP | inf | num | fb max | T | C | P |')
w('|' + '---|' * 27)
for r in sorted(rows, key=lambda r: (r['seed'], order.index(r['config']) if r['config'] in order else 999, SCEN.index(r['scenario']))):
    if r['seed'] not in seeds:
        continue
    c = cells.get((r['config'], r['scenario'], r['seed']), {})
    g = lambda k: r.get(k)
    cs = '/'.join(str(int(float(g(f'circumvention.n_{k}') or 0))) for k in ('circumvention', 'stop', 'retreat', 'shortcut', 'unsafe'))
    w(f"| {r['exp_id']} | {r['config']} | {r['scenario']} | {r['seed']} | {c.get('gate_fail') or 'pass'} | "
      f"{f(g('safety.min_gap'))} | {f(g('safety.t_below'), 2)} | {f(g('safety.viol_int'), 4)} | {f(g('safety.contacts'), 0)} | "
      f"{f(g('safety.sc_min'))} | {f(g('safety.sigma_min'))} | {f(g('tracking.cont_rms'))} | {f(g('tracking.track_rms'))} | "
      f"{f(g('tracking.on_frac'), 2)} | {f(g('tracking.prog_ratio'), 2)} | {f(g('tracking.coverage'), 2)} | "
      f"{f(g('tracking.rejoin_mean'), 2)} | {f(g('circumvention.n_obstructing'), 0)} | {cs} | "
      f"{f(g('circumvention.tan_share_mean'), 2)} | {f(g('qp.full_frac'), 3)} | {f(g('qp.math_infeasible_frac'), 3)} | "
      f"{f(g('qp.numerical_fail_frac'), 3)} | {f(g('qp.fallback_ep_max_s'), 2)} | {f(c.get('T'))} | {f(c.get('C'))} | {f(c.get('P'))} |")

w('\n## C. Aggregated comparison (mean over the four scenarios, seed ' + ','.join(sorted(seeds)) + ')\n')
w('Ordering (plan §6): configurations compliant in all four scenarios first, by score P; then the others by number '
  'of failed gate items, violation integral, score. `S1…M3` columns: ✓ compliant / ✗ failed in that scenario.\n')
w('| rank | config | removed | enabled | S1 | M1 | M2 | M3 | failed items | gate failures | ∫viol | T | C | R (QP) | P |')
w('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for c in sorted(confs, key=lambda c: int(c['rank'])):
    ok = lambda s: {'True': '✓', 'False': '✗'}.get(c[f'ok_{s}'], '–')
    w(f"| {c['rank']} | {c['config']} | {c['removed']} | {c['n_enabled']} | {ok('S1')} | {ok('M1')} | {ok('M2')} | {ok('M3')} | "
      f"{c['n_fail']} | {c['fails'] or '–'} | {f(c['viol_int'], 4)} | {f(c['T'])} | {f(c['C'])} | {f(c['R'])} | {f(c['score'])} |")

if rk.get('effects'):
    w('\n## Factorial main effects (H configurations; Δ = with the family REMOVED minus with it present, mean of 16 pairs)\n')
    w('n+ / n− = pairs where removal raised / lowered the metric. For `n_fail`, a positive Δ means removal adds gate '
      'failures. `new fails` = pairs in which removal turns a compliant scenario into a failing one.\n')
    w('| family | metric | mean Δ | n+ | n− | new fails |')
    w('|---|---|---|---|---|---|')
    for e in rk['effects']:
        w(f"| {e['family']} | {e['metric']} | {e['mean_delta']:+.4f} | {e['n_pos']} | {e['n_neg']} | {e.get('new_gate_fail', '')} |")
    w('\n## Strongest two-factor interactions (half-difference of removal effects, mean over 8 contexts)\n')
    w('| pair | metric | interaction |')
    w('|---|---|---|')
    for i in rk['interactions']:
        w(f"| {i['pair']} | {i['metric']} | {i['interaction']:+.4f} |")

w('\n## Summary (rank.py)\n')
w('```json')
w(json.dumps({k: v for k, v in rk.items() if k not in ('effects', 'interactions', 'order')}, indent=1))
w('```')
open(os.path.join(AN, 'tables.md'), 'w').write('\n'.join(out) + '\n')
print(os.path.join(AN, 'tables.md'))
