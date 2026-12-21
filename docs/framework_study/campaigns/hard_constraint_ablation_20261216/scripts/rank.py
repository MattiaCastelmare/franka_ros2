#!/usr/bin/env python3
"""Hard-constraint ablation campaign: safety gate, scores, ranking, Pareto set and factorial effects.
Definitions: CAMPAIGN_PLAN.md §6 (fixed before results). Host side, reads metrics/E###.json + EXPERIMENT_MATRIX.csv.
usage: python3 -I rank.py [--seeds 0]   (default: seed 0 only = the screening campaign)
writes analysis/: cells.csv, configs.csv, effects.csv, interactions.csv, ranking.json, tables.md
"""
import csv, itertools, json, math, os, sys

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(DOC, 'analysis')
SCEN = ['S1', 'M1', 'M2', 'M3']
FAM = {'1': 'Link Speed Cap', '2': 'Acceleration Bounds', '3': 'Velocity Envelope', '4': 'Position Braking',
       '5': 'Slew Rate'}
seeds = {s for s in (sys.argv[sys.argv.index('--seeds') + 1].split(',') if '--seeds' in sys.argv else ['0'])}


def clip01(x):
    return 0.0 if x is None or (isinstance(x, float) and math.isnan(x)) else max(0.0, min(1.0, x))


def gate(m):
    """Failed gate items of one cell (plan §6). Empty list = compliant."""
    s, f = m.get('safety') or {}, []
    if not m.get('sim_ok', False) or m.get('timed_out'):
        # a cell that ran to the end but missed its QP-rate band is a real-time failure of the configuration
        f.append('qp_rate' if (m.get('qp_rate_ok') is False and not m.get('timed_out') and not m.get('leftovers'))
                 else 'run_invalid')
    if s.get('min_gap') is None or s['min_gap'] < 0.10:
        f.append('d_safe')
    if (s.get('contacts') or 0) > 0 or s.get('scorer_contact'):
        f.append('contact')
    if s.get('sc_min') is None or s['sc_min'] < 0.02 - 0.002:
        f.append('self_collision')
    if s.get('sigma_min') is not None and s['sigma_min'] < 0.05 - 0.002:
        f.append('singularity')
    if s.get('qlim_margin') is None or s['qlim_margin'] < -0.002:
        f.append('joint_limit')
    if s.get('reflex_verdict') != 'PASS':
        f.append('reflex')
    return f


def scores(m):
    t, c, q = m['tracking'], m['circumvention'], m['qp']
    rj = t.get('rejoin_mean')
    T = sum([clip01(1 - t['cont_rms'] / 0.10), clip01(t['on_frac']), clip01(t['prog_ratio']), clip01(t['coverage']),
             clip01(1 - t['track_rms'] / 0.30), 1.0 if rj is None else clip01(1 - rj / 3.0)]) / 6
    unn = clip01(1 - (c.get('unnec_retreat_max') or 0.0) / 0.15)
    if c.get('n_obstructing'):
        parts = [clip01(c['circ_rate']), clip01(1 - c['stop_frac']), clip01(1 - c['retreat_frac']),
                 clip01(1 - c['shortcut_frac']), clip01(c.get('tan_share_mean')), clip01(c.get('enc_prog_mean')), unn]
        C = sum(parts) / len(parts)
    else:
        C = unn
    R = clip01(q.get('full_frac'))
    return T, C, R, 0.45 * T + 0.45 * C + 0.10 * R


def n_enabled(cfg):
    return 5 if cfg in ('A0', 'H0') else 5 - len(cfg) + 1


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = list(csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv'))))
    cells = {}
    for r in rows:
        p = os.path.join(DOC, 'metrics', f"{r['exp_id']}.json")
        if r['seed'] in seeds and r['status'] in ('done', 'failed'):
            m = json.load(open(p)) if os.path.exists(p) else {'sim_ok': False, 'safety': {}, 'tracking': None}
            cells[(r['config'], r['scenario'], r['seed'])] = (r, m)
    out_cells = []
    for (cfg, sk, sd), (r, m) in sorted(cells.items()):
        g = gate(m)
        if m.get('tracking'):
            T, C, R, P = scores(m)
        else:
            T = C = R = P = 0.0
        s = m.get('safety') or {}
        out_cells.append(dict(exp_id=r['exp_id'], config=cfg, scenario=sk, seed=sd, gate_fail=';'.join(g), n_fail=len(g),
                              T=round(T, 4), C=round(C, 4), R=round(R, 4), P=round(P, 4),
                              min_gap=s.get('min_gap'), viol_int=s.get('viol_int') or 0.0))
    with open(os.path.join(OUT, 'cells.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(out_cells[0])); w.writeheader(); w.writerows(out_cells)
    by = {}
    for c in out_cells:
        by.setdefault(c['config'], []).append(c)
    confs = []
    for cfg, cs in by.items():
        sc = {c['scenario'] for c in cs}
        complete = sc == set(SCEN)
        mean = lambda k: sum(c[k] for c in cs) / len(cs)
        confs.append(dict(config=cfg, removed='+'.join(FAM[d] for d in cfg[1:]) if cfg not in ('A0', 'H0') else '-',
                          n_enabled=n_enabled(cfg), complete=complete, n_scen=len(cs),
                          compliant=complete and all(c['n_fail'] == 0 for c in cs),
                          n_fail=sum(c['n_fail'] for c in cs), fails=';'.join(sorted({x for c in cs for x in c['gate_fail'].split(';') if x})),
                          viol_int=round(sum(c['viol_int'] for c in cs), 5),
                          T=round(mean('T'), 4), C=round(mean('C'), 4), R=round(mean('R'), 4), score=round(mean('P'), 4),
                          **{f'P_{s}': next((c['P'] for c in cs if c['scenario'] == s), None) for s in SCEN},
                          **{f'ok_{s}': next((c['n_fail'] == 0 for c in cs if c['scenario'] == s), None) for s in SCEN}))
    comp = sorted([c for c in confs if c['compliant']], key=lambda c: -c['score'])
    # incomplete configurations (not every scenario done) are listed last and never named best/worst
    nonc = sorted([c for c in confs if not c['compliant']],
                  key=lambda c: (not c['complete'], c['n_fail'], c['viol_int'], -c['score']))
    order = comp + nonc
    for k, c in enumerate(order, 1):
        c['rank'] = k
    with open(os.path.join(OUT, 'configs.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(order[0])); w.writeheader(); w.writerows(order)
    res = dict(seeds=sorted(seeds), n_configs=len(order), n_compliant=len(comp),
               best=comp[0]['config'] if comp else None,
               worst=[c for c in order if c['complete']][-1]['config'] if any(c['complete'] for c in order) else None,
               worst_compliant=comp[-1]['config'] if comp else None,
               best_noncompliant_by_order=next((c['config'] for c in order if c['complete'] and not c['compliant']), None),
               no_compliant_hard=not any(c['config'] != 'A0' for c in comp))
    # phase-E / video candidate (plan §9 change 4): the best compliant H config, else the least-unsafe H config
    hc = [c for c in order if c['complete'] and c['config'].startswith('H')]
    hcomp = [c for c in hc if c['compliant']]
    res['candidate'] = (hcomp[0] if hcomp else hc[0])['config'] if hc else None
    res['candidate_kind'] = 'best compliant' if hcomp else 'least-unsafe (no compliant H config)'
    if comp:
        best = comp[0]['score']
        near = [c for c in comp if c['score'] >= best - 0.02]
        res['simplest_comparable'] = sorted(near, key=lambda c: (c['n_enabled'], -c['score']))[0]['config']
    # best per scenario among configs compliant in that scenario
    res['best_per_scenario'] = {}
    for s in SCEN:
        ok = [c for c in confs if c.get(f'ok_{s}') and c.get(f'P_{s}') is not None]
        if ok:
            b = max(ok, key=lambda c: c[f'P_{s}']); res['best_per_scenario'][s] = (b['config'], b[f'P_{s}'])
    # Pareto over (safety, T, C); safety = -viol_int with every compliant config at 0
    def obj(c):
        return (0.0 if c['compliant'] else -c['viol_int'] - 1e-3 * c['n_fail'], c['T'], c['C'])
    par, full = [], [c for c in confs if c['complete']]
    for c in full:
        o = obj(c)
        if not any(all(a >= b for a, b in zip(obj(d), o)) and any(a > b for a, b in zip(obj(d), o)) for d in full if d is not c):
            par.append(c['config'])
    res['pareto'] = sorted(par)
    # factorial (H configurations only, complete ones)
    H = {c['config']: c for c in confs if c['config'].startswith('H') and c['complete']}
    def code(bits):
        rem = ''.join(d for d, b in zip('12345', bits) if b)
        return 'H' + rem if rem else 'H0'
    eff, inter = [], []
    if len(H) == 32:
        for i, d in enumerate('12345'):
            for metric in ('score', 'T', 'C', 'R', 'n_fail'):
                diffs = []
                for bits in itertools.product((0, 1), repeat=4):
                    b0 = list(bits[:i]) + [0] + list(bits[i:]); b1 = list(bits[:i]) + [1] + list(bits[i:])
                    diffs.append(H[code(b1)][metric] - H[code(b0)][metric])
                eff.append(dict(family=FAM[d], digit=d, metric=metric, mean_delta=round(sum(diffs) / 16, 4),
                                n_pos=sum(x > 1e-9 for x in diffs), n_neg=sum(x < -1e-9 for x in diffs)))
            for s in SCEN:
                diffs, fails = [], 0
                for bits in itertools.product((0, 1), repeat=4):
                    b0 = list(bits[:i]) + [0] + list(bits[i:]); b1 = list(bits[:i]) + [1] + list(bits[i:])
                    p0, p1 = H[code(b0)][f'P_{s}'], H[code(b1)][f'P_{s}']
                    diffs.append(p1 - p0); fails += (H[code(b1)][f'ok_{s}'] is False and H[code(b0)][f'ok_{s}'] is True)
                eff.append(dict(family=FAM[d], digit=d, metric=f'P_{s}', mean_delta=round(sum(diffs) / 16, 4),
                                n_pos=sum(x > 1e-9 for x in diffs), n_neg=sum(x < -1e-9 for x in diffs), new_gate_fail=fails))
        for (i, di), (j, dj) in itertools.combinations(enumerate('12345'), 2):
            for metric in ('score', 'n_fail'):
                vals = []
                for bits in itertools.product((0, 1), repeat=3):
                    def y(a, b):
                        full = list(bits); full.insert(i, a); full.insert(j, b)
                        return H[code(full)][metric]
                    vals.append(((y(1, 1) - y(0, 1)) - (y(1, 0) - y(0, 0))) / 2)
                inter.append(dict(pair=f'{FAM[di]} x {FAM[dj]}', metric=metric, interaction=round(sum(vals) / 8, 4)))
        for e in [x for x in eff if x['metric'] == 'score']:
            e['consistent_improve'] = e['n_pos'] >= 14 and next(
                y for y in eff if y['digit'] == e['digit'] and y['metric'] == 'n_fail')['n_pos'] == 0
        with open(os.path.join(OUT, 'effects.csv'), 'w', newline='') as f:
            keys = sorted({k for e in eff for k in e}); w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(eff)
        with open(os.path.join(OUT, 'interactions.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(inter[0])); w.writeheader(); w.writerows(inter)
    res['effects'] = eff
    res['interactions'] = sorted(inter, key=lambda x: -abs(x['interaction']))[:12]
    res['order'] = [dict(rank=c['rank'], config=c['config'], compliant=c['compliant'], score=c['score'], T=c['T'],
                         C=c['C'], R=c['R'], n_fail=c['n_fail'], fails=c['fails']) for c in order]
    json.dump(res, open(os.path.join(OUT, 'ranking.json'), 'w'), indent=1)
    print(json.dumps({k: v for k, v in res.items() if k not in ('effects', 'interactions', 'order')}, indent=1))


if __name__ == '__main__':
    main()
