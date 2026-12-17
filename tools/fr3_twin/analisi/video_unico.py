#!/usr/bin/env python3
"""12/12/2026 (the user: "one video where the grasps play one after the other"): every hand-over of the given twin runs, in order,
from the runs' own videos, with a banner (run, trial, object, offer, outcome, time to the closing that held, pushes / hand contact),
into one mp4. python3 video_unico.py OUT.mp4 RUN [RUN ...]"""
import csv, json, os, sys
import cv2
from obiettivo import R as RIS, hand_force_text, held_times, low_contact
out, runs = sys.argv[1], sys.argv[2:]
w = None
n_tot = 0
for run in runs:
    rows = [json.loads(l) for l in open(os.path.join(RIS, run + '.jsonl'))]
    times = [float(r['sim_t']) for r in csv.DictReader(open(os.path.join(RIS, 'video', run + '.csv')))]
    cap = cv2.VideoCapture(os.path.join(RIS, 'video', run + '.mp4'))
    fps = cap.get(cv2.CAP_PROP_FPS) or 10.0
    for r in rows:
        t, lift = held_times(r)
        ok = r['success']
        txt = f"{run}  consegna {r['n']}/{len(rows)}  {r['object']} ({r.get('offer')}, mano {r.get('hand_side')})"
        peak = r.get('hand_force_max_n')
        txt += f'   picco mano {hand_force_text(peak)}'
        res = 'PRESA' if ok else 'FALLITA: ' + r['outcome'].split(' (')[0]
        if ok and t is not None:
            res += f'   chiusura {t:.2f} s'
            res += f'   sollevamento {lift:.3f} s' if lift is not None else '   sollevamento n.d.'
        extra = []
        bump = r.get('bump_n')
        extra.append(f'urto oggetto {bump:.1f} N' if bump is not None else 'urto n.d.')
        if r.get('clearance_cm') is not None and r['clearance_cm'] < 0:
            extra.append('pinza sulla mano')
        clean = low_contact(r, lift)
        col = (60, 200, 60) if clean else (40, 170, 230) if ok else (60, 60, 230)
        caption = res + ('   ' + ', '.join(extra) if extra else '')
        width = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)[0][0]
        scale = 0.65 * min(1.0, (cap.get(cv2.CAP_PROP_FRAME_WIDTH) - 20) / max(width, 1))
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
            cv2.putText(canvas, caption, (10, 50), cv2.FONT_HERSHEY_SIMPLEX, scale, col, 2, cv2.LINE_AA)
            w.write(canvas)
        n_tot += 1
    cap.release()
    print(run, 'done', flush=True)
w.release()
print(n_tot, 'hand-overs in', out)
