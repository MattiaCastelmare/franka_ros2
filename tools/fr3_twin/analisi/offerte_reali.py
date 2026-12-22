#!/usr/bin/env python3
"""Real offers against the twin's: where the person really holds the object out to the FR3 (21/12/2026, for the lab session of 22/12).

The twin's 146 offers may be farther than the real ones (65-78 cm from the base, where the FR3 cannot keep the tool vertical): this
measures the real distribution, so that the twin's scenario can be weighted on it.

An offer = a line "HOME -> CONFIRM (hand held out ... palm NN cm from the base)" of the brain: the same line, from the same code, in a
lab run's follow.log and in a twin run's log, so the distance is measured the same way on both sides. With the run's bag (the
container's ROS: rosbag2_py) also the palm in the base frame at that moment and in the next OFFER_S seconds (median), and how still
it is (palm speed median): /handover/hand_state. The twin side also gives its true offer point ('give' of the .jsonl).

  # in the container (the bag needs ROS):
  python3 offerte_reali.py --real /ros2_ws/src/experiment_logs/franka_voice_20261222_* --twin /ros2_ws/src/risultati/H164_*.jsonl
  # without bags: only the distance from the follow.log lines
  python3 offerte_reali.py --real <run folders> --twin <twin .jsonl> --no-bag

Output (--out, default risultati/tempo7/offerte_reali): offerte_reali.csv (one row per real offer), confronto.md (percentiles real /
twin), confronto.png (histograms). Coordinates in metres in the robot's base frame, z up."""
import argparse
import csv
import glob
import json
import os
import re
import statistics
import sys
from pathlib import Path

import numpy as np

LINE = re.compile(r'\[(\d+\.\d+)\] \[handover_manager\]: \w+ -> CONFIRM \(hand held out[^)]*palm (\d+) cm from the base\)')
OFFER_S = 1.0


def real_offers(run, use_bag):
    """[(t, dist_cm_from_log, palm_xyz or None, palm_median_xyz or None, speed_median or None)] of one lab run folder."""
    log = Path(run) / 'follow.log'
    if not log.exists():
        print(f'{run}: no follow.log', file=sys.stderr)
        return []
    offers = [(float(m.group(1)), float(m.group(2))) for m in LINE.finditer(log.read_text(errors='replace'))]
    palm = bag_palm(run) if use_bag else None
    out = []
    for t, d in offers:
        row = dict(run=Path(run).name, t=t, dist_log_cm=d)
        if palm is not None and len(palm[0]):
            ts, xyz, sp = palm
            i = int(np.searchsorted(ts, t))
            w = (ts >= t) & (ts <= t + OFFER_S)
            if 0 < i < len(ts) and abs(ts[min(i, len(ts) - 1)] - t) < 0.3:
                row.update(zip(('x', 'y', 'z'), np.round(xyz[min(i, len(ts) - 1)], 4)))
            if w.sum() >= 3:
                m = np.median(xyz[w], axis=0)
                row.update(x_med=round(float(m[0]), 4), y_med=round(float(m[1]), 4), z_med=round(float(m[2]), 4),
                           r_med=round(float(np.hypot(m[0], m[1])), 4), speed_med=round(float(np.nanmedian(sp[w])), 4))
        out.append(row)
    return out


def bag_palm(run):
    """(t [s unix], palm xyz [n, 3], palm speed [n]) from /handover/hand_state of the run's bag; None without one."""
    bags = sorted(glob.glob(os.path.join(run, 'bag*')))
    if not bags:
        return None
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        print('no ROS here: --no-bag, or run it in the container', file=sys.stderr)
        return None
    ts, xyz, sp = [], [], []
    for b in bags:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=b, storage_id=''), rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        if '/handover/hand_state' not in types:
            continue
        cls = get_message(types['/handover/hand_state'])
        r.set_filter(rosbag2_py.StorageFilter(topics=['/handover/hand_state']))
        while r.has_next():
            _, data, t = r.read_next()
            m = deserialize_message(data, cls)
            if not (m.valid and m.position_valid):
                continue
            ts.append(t * 1e-9)
            p = m.palm_position
            xyz.append((p.x, p.y, p.z))
            sp.append(m.palm_speed if m.velocity_valid else np.nan)
    return np.array(ts), np.array(xyz, float).reshape(-1, 3), np.array(sp, float)


def twin_offers(files):
    """The twin's offers: the brain's distance at each look start (the trial's phases) and the true offer point ('give')."""
    out = []
    for f in files:
        for line in Path(f).read_text().splitlines():
            r = json.loads(line)
            g = r.get('give') or [np.nan] * 3
            d = [float(m.group(1)) for _, _, why in r.get('phases', []) for m in [re.search(r'palm (\d+) cm from the base', why or '')] if m]
            out.append(dict(label=Path(f).stem, object=r.get('object'), palm=r.get('palm'), side=r.get('hand_side'),
                            dist_log_cm=d[0] if d else np.nan, x=g[0], y=g[1], z=g[2], r=float(np.hypot(g[0], g[1])),
                            sway_mm=r.get('sway_mm', np.nan), success=bool(r.get('success'))))
    return out


def pct(v):
    v = [float(x) for x in v if x is not None and np.isfinite(x)]
    if not v:
        return '–'
    p = np.percentile(v, [10, 50, 90])
    return f'{p[0]:.2f} / {p[1]:.2f} / {p[2]:.2f} (n {len(v)})'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--real', nargs='+', required=True, help='lab run folders (follow.log, bag/)')
    ap.add_argument('--twin', nargs='*', default=[], help='twin result .jsonl files')
    ap.add_argument('--no-bag', action='store_true')
    ap.add_argument('--out', default=str(Path(__file__).resolve().parents[3] / 'risultati/tempo7/offerte_reali'))
    a = ap.parse_args()
    real = [o for run in a.real for o in real_offers(run, not a.no_bag)]
    twin = twin_offers([f for p in a.twin for f in glob.glob(p)])
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    keys = sorted({k for o in real for k in o}, key=lambda k: (k not in ('run', 't'), k))
    with (out / 'offerte_reali.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(real)
    rows = [('distance from the base, from the brain line [m]', pct([o['dist_log_cm'] / 100 for o in real]),
             pct([o['dist_log_cm'] / 100 for o in twin]))]
    for k, name in (('r_med', 'palm distance from the base axis, xy [m]'), ('z_med', 'palm height over the base [m]'),
                    ('x_med', 'palm x (forward) [m]'), ('y_med', 'palm y (left) [m]')):
        tk = {'r_med': 'r', 'z_med': 'z', 'x_med': 'x', 'y_med': 'y'}[k]
        rows.append((name, pct([o.get(k) for o in real]), pct([o.get(tk) for o in twin]) + ' (true offer point)'))
    rows.append(('palm speed in the first second [m/s] / twin sway [mm]', pct([o.get('speed_med') for o in real]),
                 pct([o.get('sway_mm') for o in twin])))
    far = [o for o in twin if np.isfinite(o['r']) and o['r'] > 0.65]
    md = ['# Real offers against the twin\'s', '', f'Real: {len(real)} offers in {len(a.real)} runs. Twin: {len(twin)} offers in '
          f'{len(a.twin)} file patterns.', '', 'p10 / p50 / p90.', '', '| measure | real | twin |', '|---|---|---|']
    md += [f'| {n} | {r} | {t} |' for n, r, t in rows]
    if twin:
        md += ['', f'Twin offers farther than 0.65 m from the base axis: {len(far)} of {len(twin)}, held '
               f'{sum(o["success"] for o in far)}; nearer: held {sum(o["success"] for o in twin if o not in far)} of {len(twin) - len(far)}.']
    (out / 'confronto.md').write_text('\n'.join(md) + '\n')
    print('\n'.join(md))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(12, 3.4))
        for i, (rk, tk, name) in enumerate((('dist_log_cm', 'dist_log_cm', 'distance from the base, brain line [cm]'),
                                            ('r_med', 'r', 'palm xy distance [m]'), ('z_med', 'z', 'palm height [m]'))):
            rv = [o.get(rk) for o in real if o.get(rk) is not None and np.isfinite(o.get(rk))]
            tv = [o.get(tk) for o in twin if o.get(tk) is not None and np.isfinite(o.get(tk))]
            if rv or tv:
                lo, hi = min(rv + tv), max(rv + tv)
                bins = np.linspace(lo, hi + 1e-9, 16)
                ax[i].hist(tv, bins, alpha=0.5, density=True, label=f'twin ({len(tv)})')
                ax[i].hist(rv, bins, alpha=0.6, density=True, label=f'real ({len(rv)})')
            ax[i].set_title(name, fontsize=9)
            ax[i].legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(out / 'confronto.png', dpi=130)
    except Exception as err:   # noqa: BLE001 (the figure is a bonus)
        print(f'figure not made: {err!r}', file=sys.stderr)
    print(f'-> {out}')


if __name__ == '__main__':
    main()
