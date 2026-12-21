#!/usr/bin/env python3
"""Per-family mechanism evidence (HOST): over the 32 H configurations, seed 0, mean of diagnostics with the family
PRESENT vs REMOVED (16 configurations each, 64 cells each), plus counts. Writes analysis/family_evidence.csv/.md."""
import csv, os
DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FAM = {'1': 'Link Speed Cap', '2': 'Acceleration Bounds', '3': 'Velocity Envelope', '4': 'Position Braking', '5': 'Slew Rate'}
R = [r for r in csv.DictReader(open(os.path.join(DOC, 'RESULTS.csv'))) if r['seed'] == '0' and r['config'].startswith('H')]
fl = lambda x: float(x) if x not in ('', 'None', 'nan', None) else float('nan')
K = [('qp.math_infeasible_frac', 'mean'), ('qp.box_empty_frac', 'mean'), ('qp.fallback_ep_max_s', 'mean'),
     ('safety.min_gap', 'mean'), ('safety.viol_int', 'mean'), ('safety.contacts', 'sum'),
     ('safety.reflex_verdict', 'fails'), ('safety.reflex_trips', 'sum'), ('safety.sc_min', 'min'), ('safety.sigma_min', 'min'),
     ('tracking.on_frac', 'mean'), ('tracking.prog_ratio', 'mean'), ('tracking.cont_rms', 'mean'),
     ('circumvention.n_circumvention', 'sum'), ('circumvention.n_retreat', 'sum'), ('circumvention.n_stop', 'sum'),
     ('circumvention.n_unsafe', 'sum'), ('accel.acc_req_max', 'mean'), ('accel.acc_exec_err_p99', 'mean'),
     ('accel.jerk_p99', 'mean'), ('accel.tau_sat_frac', 'mean'), ('safety.rate_clips', 'mean')]
out = []
for d, nm in FAM.items():
    for present in (True, False):
        g = [r for r in R if (d not in r['config'][1:]) == present]
        row = dict(family=nm, state='present' if present else 'removed', n=len(g))
        for k, how in K:
            if how == 'fails':
                row[k] = sum(r[k] != 'PASS' for r in g)
            else:
                v = [fl(r.get(k)) for r in g]; v = [x for x in v if x == x]
                row[k] = round({'mean': sum(v) / len(v) if v else float('nan'), 'sum': sum(v), 'min': min(v) if v else float('nan')}[how], 4)
        out.append(row)
with open(os.path.join(DOC, 'analysis', 'family_evidence.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
hdr = ['family', 'state'] + [k.split('.')[1] for k, _ in K]
md = ['| ' + ' | '.join(hdr) + ' |', '|' + '---|' * len(hdr)]
for r in out:
    md.append('| ' + ' | '.join(str(r[k]) for k in ['family', 'state'] + [k for k, _ in K]) + ' |')
open(os.path.join(DOC, 'analysis', 'family_evidence.md'), 'w').write('\n'.join(md) + '\n')
print('\n'.join(md))
