#!/usr/bin/env python3
"""22/12/2026: the user's 11 offers of the lab (run 165731) for the twin's PHYSICAL trials (grasp_sim.py, GRASP_SIM_LAB_OFFERS=<json>): the palm's pose,
where the person stood and faced (human/lab_track.py) and the object in the hand, its place and axis measured on the D405 depth.
  python3 lab_offers.py <objects.npy> <out.json>"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import lab_objects as L  # noqa: E402

UP = np.array([0.0, 0.0, 1.0])
unit = lambda v: np.asarray(v, float) / np.linalg.norm(v)


def frame(z=None, y=None, x=None):
    """A right-handed frame with the first given axis exact, the second made orthogonal."""
    A = {k: unit(v) for k, v in (('z', z), ('y', y), ('x', x)) if v is not None}
    (k1, a), (k2, b) = list(A.items())[:2]
    b = unit(b - (b @ a) * a)
    A = {k1: a, k2: b}
    if 'x' not in A:
        A['x'] = np.cross(A['y'], A['z'])
    elif 'y' not in A:
        A['y'] = np.cross(A['z'], A['x'])
    else:
        A['z'] = np.cross(A['x'], A['y'])
    return np.column_stack([A['x'], A['y'], A['z']])


def object_pose(label, o):
    """(centre, rotation) in the base of the object whose visible surface was measured: ce the surface's middle, ax from its far end to the hand."""
    ce, ax, palm = o['ce'], o['ax'], o['palm']
    out = -ax
    if label in ('cavalletto', 'penna', 'bottiglia'):
        n = unit(UP - (UP @ ax) * ax)
        r, half, seen = {'cavalletto': (0.014, 0.070, 0.079), 'penna': (0.005, 0.070, 0.108), 'bottiglia': (0.033, 0.110, 0.150)}[label]
        return ce + ax * (half - seen / 2.0) - r * n, frame(z=out, y=n)
    if label in ('telefono', 'carte'):
        n = unit(UP - (UP @ ax) * ax)
        half, seen, th = (0.075, 0.115, 0.0045) if label == 'telefono' else (0.045, 0.082, 0.010)
        return ce + ax * (half - seen / 2.0) - th * n, frame(z=out, y=n)
    if label.startswith('airpods'):
        n = unit(UP - (UP @ ax) * ax)
        return ce - 0.0105 * n, frame(z=n, y=ax)
    if label == 'nastro':
        n = unit(UP - (UP @ ax) * ax)
        return ce - 0.045 * n, frame(z=ax, y=n)
    if label.startswith('tazza'):
        d = (ce - palm) * [1.0, 1.0, 0.0]
        return ce + [0.0, 0.0, 0.040], frame(z=UP, x=(d if label == 'tazza_corpo' else -d))
    return ce - 0.0375 * UP, np.eye(3)     # palla


def main():
    O, out = np.load(sys.argv[1], allow_pickle=True).item(), {}
    post = {'pinch': 'pinch', 'palm': 'flat', 'onfingers': 'flat', 'end': 'power', 'fist': 'power', 'fist_base': 'power', 'handle': 'power'}
    for label, name, mode, _t in L.OFFERS:
        o = O[label]
        c, Ro = object_pose(label, o)
        Rh = np.asarray(o['R'])
        t = Rh.T @ (c - o['palm'])
        out.setdefault(name, []).append(dict(label=label, posture=post[mode], palm=L.LAB[name][2], t=t.tolist(), R=(Rh.T @ Ro).tolist(), mode='lab_' + label,
                                             side='r', stand=np.asarray(o['stand']).tolist(), facing=np.asarray(o['facing']).tolist(), skin=True, grip=None,
                                             upright=False, pose=mode, give=np.asarray(o['palm']).tolist(), Rh=Rh.tolist()))
        print('%-14s %-13s oggetto nella mano cm %s, centro in base %s, %d g' % (label, name, (100 * t).round(1), (100 * c).round(1), 1000 * L.LAB[name][0]))
    json.dump(out, open(sys.argv[2], 'w'))


if __name__ == '__main__':
    main()
