#!/usr/bin/env python3
"""12/12/2026 (the user: "show me on screen all those that do not meet the 5 s"): of the given twin runs, every hand-over that is not
'held within 5 s, no push >= 30 N, never on the hand' (failed, held after 5 s, pushed, the gripper touching or pressing the hand): its
clip into ~/Desktop/annotazioni/prese_oltre_5s_2026-12-12 for player_obiettivo.py (port 8775). The full mp4 is kept.
  python3 taglia_obiettivo.py RUN [RUN ...]"""
import csv, json, os, sys
import cv2
from obiettivo import R as RIS, hand_force_text, held_times, low_contact
OUT = os.path.expanduser(os.environ.get('TAGLIA_OUT', '~/Desktop/annotazioni/prese_oltre_5s_2026-12-12'))
ALL = os.environ.get('TAGLIA_TUTTE', '0') == '1'   # 12/12 evening: every hand-over (the best configuration shown whole)


def why(r):
    _, t = held_times(r)
    w = []
    if not r['success']:
        w.append('fallita: ' + r['outcome'].split(' (')[0])
    elif t is None:
        w.append('tempo di sollevamento assente')
    elif t > 5.0:
        w.append(f'sollevamento a {t:.3f} s')
    if (r.get('bump_n') or 0) >= 30:
        w.append(f"spinta {r['bump_n']:.0f} N")
    if r.get('clearance_cm') is not None and r['clearance_cm'] < 0:
        w.append(f"pinza sulla mano ({r['clearance_cm']} cm)")
    if (r.get('hand_force_max_n') or 0) > 0:
        w.append(f"forza sulla mano {hand_force_text(r['hand_force_max_n'])}")
    if not w and not low_contact(r, t):
        w.append('misure di contatto incomplete')
    return w, t


def main():
    os.makedirs(os.path.join(OUT, 'clips'), exist_ok=True)
    cj = os.path.join(OUT, 'clips.json')
    clips = [c for c in (json.load(open(cj)) if os.path.exists(cj) else []) if c['run'] not in sys.argv[1:]]
    for run in sys.argv[1:]:
        vid, meta = os.path.join(RIS, 'video', run + '.mp4'), os.path.join(RIS, 'video', run + '.csv')
        rows = [json.loads(l) for l in open(os.path.join(RIS, run + '.jsonl'))]
        times = [float(r['sim_t']) for r in csv.DictReader(open(meta))]
        cap = cv2.VideoCapture(vid)
        fps = cap.get(cv2.CAP_PROP_FPS) or 10.0
        for r in rows:
            w, t = why(r)
            if not w and not ALL:
                continue
            if not w:
                w = [f'sollevamento a {t:.3f} s']
            t0, t1 = r['sim_t0'] - 0.5, r['sim_t1'] + 2.0
            f0 = next((i for i, x in enumerate(times) if x >= t0), len(times))
            f1 = next((i for i, x in enumerate(times) if x > t1), len(times))
            name = f"{run}_t{r['n']:02d}_{r['object']}.webm"
            vw = cv2.VideoWriter(os.path.join(OUT, 'clips', name), cv2.VideoWriter_fourcc(*'VP80'), fps, (960, 480))
            cap.set(cv2.CAP_PROP_POS_FRAMES, f0)
            for _ in range(f1 - f0):
                ok, fr = cap.read()
                if not ok:
                    break
                vw.write(fr)
            vw.release()
            clips.append({'id': name[:-5], 'clip': 'clips/' + name, 'run': run, 'n': r['n'], 'object': r['object'], 'success': r['success'],
                          'outcome': ' | '.join(w), 'close_s': r.get('close_s'), 'lift_s': t, 'offer': r.get('offer'), 'hand_side': r.get('hand_side'),
                          'bump_n': r.get('bump_n'), 'clearance_cm': r.get('clearance_cm'), 'hand_force_n': r.get('hand_force_max_n'),
                          'seconds': round(t1 - t0, 1)})
        cap.release()
        print(run, 'cut', flush=True)
    clips.sort(key=lambda c: (c['object'], c['run'], c['n']))
    json.dump(clips, open(cj, 'w'), indent=1)
    print(len(clips), 'clips in', OUT)


if __name__ == '__main__':
    main()
