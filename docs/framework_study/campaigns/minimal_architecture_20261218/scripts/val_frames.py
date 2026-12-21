"""Hard-constraint campaign: validation frame strips (HOST, ffmpeg). Frames are selected by INDEX (30 fps, same
clock-pair anchoring as compose3.py); `-ss` seeking is wrong on these ximagesrc recordings (it returned frames from the wrong times; the arm appeared frozen while the data show it moving).
usage: val_frames.py <raw tag> <out name> <t1,t2,...>   (episode times, s)
"""
import json, subprocess, sys, os
import numpy as np
RAW = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/minimal_arch_20261218/videos/raw')
OUT = os.path.expanduser('~/franka_baseline_evidence/cbf_reactivity/minimal_arch_20261218/videos/validation')
os.makedirs(OUT, exist_ok=True)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
def anchor_s(raw, tsim):
    Ls = open(raw + '.clock').read().split('\n'); w0 = float(Ls[0].split()[1])
    C = np.array([[float(x) for x in l.split()] for l in Ls[1:] if l.strip()])
    bb, aa = np.polyfit(C[:, 0], C[:, 1], 1)
    return (tsim - aa) / bb - w0
tag, name = sys.argv[1], sys.argv[2]; times = [float(x) for x in sys.argv[3].split(',')]
raw = os.path.join(RAW, tag); t0 = json.load(open(raw + '.prep.json'))['t0']
fr = []
for t in times:
    f = f'/tmp/claude-1000/s/802168226459/scratchpad/{tag}_{t:.1f}.png'
    s = anchor_s(raw, t0 + t)
    k=int(round(s*30))
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', raw + '.mkv', '-frames:v', '1',
                    '-vf', f"select=eq(n\\,{k}),{os.environ.get('VCROP', 'crop=320:300:330:120,scale=480:450')},drawtext=fontfile={FONT}:text='t={t:.1f} s':x=6:y=6:fontsize=18:fontcolor=yellow:box=1:boxcolor=black@0.6", f], check=True)
    fr.append(f)
ins = sum([['-i', f] for f in fr], [])
out = os.path.join(OUT, f'{name}_zoom.png')
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error'] + ins + ['-filter_complex', ''.join(f'[{i}:v]' for i in range(len(fr))) + f'hstack=inputs={len(fr)}', out], check=True)
print(out)
