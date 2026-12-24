#!/usr/bin/env python3
"""24/12/2026: solve the natural grips (natural.py) of every object and way offered by the twin, VARIANTS each -> natural_grips.json.
  build_natural_grips.py JOBS.json [WORKERS]      JOBS: [[object, mode, ...], ...] (the ones already in the table are done again)"""
import json, os, sys
from multiprocessing import Pool
os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
HERE = os.path.dirname(os.path.abspath(__file__))
TRY = 6                                                                 # solved per object and way; the firm ones kept, at most VARIANTS
sys.path[:0] = [os.path.dirname(HERE), HERE]
os.environ.setdefault('GRASP_SIM_LAB_OFFERS', os.path.join(HERE, '..', '..', 'tools', 'fr3_twin', 'prese_lab', 'offerte_lab_165731.json'))
import numpy as np
import natural as N
import scene


def firm(r):
    """Held for real: on the open palm at least two of fingers and palm under it, else the thumb and two fingers on it; nothing entering the hand."""
    g = r['gaps_mm']
    on = [f for f, v in g.items() if v < 1.5]
    return min(g.values()) > -1.2 and (len(on) >= 2 if r['pose'] == 'palm' else 'thumb' in on and len(set(on) - {'thumb', 'palm'}) >= 2)


def one(a):
    name, mode, k = a
    parts = scene.OBJECTS[name]['parts']
    r = N.solve(name, parts, scene.object_points(name, 500), mode, np.random.default_rng([k, 7]), upright=name in scene._grips().UPRIGHT, near_z=scene.U_PINCH)
    if r is None:
        return N.key(name, parts, mode), None
    co = {f: round(1000 * c[0], 1) for f, c in r.pop('contacts').items()}
    r = {q: (np.round(v, 5).tolist() if isinstance(v, np.ndarray) else v) for q, v in r.items()}
    r['chain'] = {f: np.round(c, 5).tolist() for f, c in r['chain'].items()}
    return N.key(name, parts, mode), dict(r, gaps_mm=co)


if __name__ == '__main__':
    jobs = sorted({(j[0], j[1]) for j in json.load(open(sys.argv[1]))})
    T = json.load(open(N.TABLE)) if os.path.exists(N.TABLE) else {}
    new = {}
    with Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 8) as p:
        for k, r in p.imap_unordered(one, [(n, m, v) for n, m in jobs for v in range(TRY)]):
            new.setdefault(k, []).append(r)
    out = {k: sum(1 for r in v if r and not firm(r)) for k, v in new.items()}
    print('variants left out (thumb or fingers off the object):', {k: n for k, n in out.items() if n})
    new = {k: [r for r in v if r and firm(r)] for k, v in new.items()}
    bad = [k for k, v in new.items() if not any(v)]
    T.update({k: sorted(v, key=lambda r: json.dumps(r['t']))[:N.VARIANTS] for k, v in new.items() if any(v)})
    json.dump(T, open(N.TABLE, 'w'))
    print(len(new), 'objects x ways solved;', 'NONE:' if bad else 'all have a grip', *bad)
