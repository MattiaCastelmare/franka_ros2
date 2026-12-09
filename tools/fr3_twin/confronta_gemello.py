#!/usr/bin/env python3
"""8/12/2026: FR3 twin runs side by side: held, closes, drops, reflexes, robot-hand contact lines > 50 N, trials with the gripper
on the hand (clearance < 0), left-hand offers started, arm guard and relook log lines.  confronta_gemello.py <label> ..."""
import json, re, sys, collections
R = '/home/federico/Desktop/franka_ros2/risultati/'
for l in sys.argv[1:]:
    try:
        r = [json.loads(x) for x in open(R + l + '.jsonl')]
        log = open(R + l + '.log', errors='ignore').read()
        meta = json.load(open(R + l + '.json'))
    except OSError:
        print(f'{l:40s} missing'); continue
    left = [x for x in r if x['hand_side'] == 'l']
    sl = sum(1 for x in left if any(p[1] == 'PREGRASP' for p in x['phases']))
    big = sum(1 for m in re.findall(r'contact fr3_\S+ - (\S+): (\d+) N', log) if int(m[1]) > 50 and not m[0].startswith(('cup', 'mouse', 'ball', 'box', 'can', 'bottle', 'hammer', 'pen', 'watch', 'cube', 'screwdriver')))
    bigo = sum(1 for m in re.findall(r'contact fr3_link[1-7] - (\S+): (\d+) N', log) if int(m[1]) > 50 and m[0].startswith(('cup', 'mouse', 'ball', 'box', 'can', 'bottle', 'hammer', 'pen', 'watch', 'cube', 'screwdriver')))
    clr = sum(1 for x in r if x.get('clearance_cm') is not None and x['clearance_cm'] < 0)
    print(f"{l:40s} rtf {meta.get('real_time_factor')} held {sum(x['success'] for x in r):2d}/{len(r)} closes {sum(1 for x in r if x.get('close_s') is not None):2d} "
          f"drops {sum(1 for x in r if 'dropped' in x['outcome'])} reflexes {len(re.findall('REFLEX', log))} hand-contacts>50N {big} "
          f"arm-object>50N {bigo} gripper-on-hand {clr} left {sl}/{len(left)} guard {len(re.findall('arm guard: [-0-9]|arm guard: fr3', log))} relook {len(re.findall('relook: best', log))}")
    print('    fails:', dict(collections.Counter(x['outcome'][:40] for x in r if not x['success']).most_common(5)))
