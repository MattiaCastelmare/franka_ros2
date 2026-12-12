#!/usr/bin/env python3
"""12/12/2026 (the user: "one video where the grasps play one after the other"): every hand-over of the given twin runs, in order,
from the runs' own videos, with a banner (run, trial, object, offer, outcome, time to the closing that held, pushes / hand contact),
into one mp4. python3 video_unico.py OUT.mp4 RUN [RUN ...]"""
import csv, json, os, sys
import cv2
RIS = os.path.expanduser('~/Desktop/franka_ros2/risultati')
out, runs = sys.argv[1], sys.argv[2:]
w = None
n_tot = 0
for run in runs:
    rows = [json.loads(l) for l in open(os.path.join(RIS, run + '.jsonl'))]
    times = [float(r['sim_t']) for r in csv.DictReader(open(os.path.join(RIS, 'video', run + '.csv')))]
    cap = cv2.VideoCapture(os.path.join(RIS, 'video', run + '.mp4'))
    fps = cap.get(cv2.CAP_PROP_FPS) or 10.0
    for r in rows:
        c = [p[0] for p in r['phases'] if p[1] == 'CLOSE']
        t = (r.get('close_s') or 0.0) + ((c[-1] - c[0]) if c else 0.0)
        ok = r['success']
        txt = f"{run}  consegna {r['n']}/22  {r['object']} ({r.get('offer')}, mano {r.get('hand_side')})"
        res = (f'PRESA in {t:.1f} s' if ok else 'FALLITA: ' + r['outcome'].split(' (')[0])
        extra = []
        if (r.get('bump_n') or 0) >= 30:
            extra.append(f"spinta {r['bump_n']:.0f} N")
        if r.get('clearance_cm') is not None and r['clearance_cm'] < 0:
            extra.append('pinza sulla mano')
        col = (60, 200, 60) if ok and t <= 5.0 and not extra else (40, 170, 230) if ok else (60, 60, 230)
        f0 = next((i for i, x in enumerate(times) if x >= r['sim_t0'] - 0.3), len(times))
        f1 = next((i for i, x in enumerate(times) if x > r['sim_t1'] + 1.0), len(times))
        cap.set(cv2.CAP_PROP_POS_FRAMES, f0)
        for _ in range(f1 - f0):
            okf, fr = cap.read()
            if not okf:
                break
            if w is None:
                h, wd = fr.shape[:2]
                w = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (wd, h + 60))
            canvas = cv2.copyMakeBorder(fr, 60, 0, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25))
            cv2.putText(canvas, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
            cv2.putText(canvas, res + ('   ' + ', '.join(extra) if extra else ''), (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
            w.write(canvas)
        n_tot += 1
    cap.release()
    print(run, 'done', flush=True)
w.release()
print(n_tot, 'hand-overs in', out)
