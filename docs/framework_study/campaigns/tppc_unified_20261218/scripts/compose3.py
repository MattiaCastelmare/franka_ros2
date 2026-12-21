#!/usr/bin/env python3
"""Hard-constraint campaign: synchronised 3-way comparison video with the annotation strip (HOST, ffmpeg).
Adapted from R10 compose_r5.py (same crop, clock-pair anchoring, 30 fps, identical camera from render_cell.sh) and
annot_piece.py (strip + moving cursor). All panels show the same episode-time window [a, b] at the same speed.
usage: compose3.py <out.mp4> <title> <a> <b> <speed> <strip.png> '<json list of {label, raw, summary}>'
  raw = <videos/raw>/<tag> (no extension; .mkv, .clock, .prep.json beside it); speed 1 = real sim time.
"""
import json, os, subprocess, sys
import numpy as np
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
FPS = 30
PW = int(os.environ.get('PANEL_W', '634'))            # panel width; height keeps the 950:590 crop aspect
PH = int(round(PW * 590 / 950)) + 46
SF = 11 if PW >= 600 else 9                            # summary font, so the line fits a narrow panel
SH = int(os.environ.get('STRIP_H', '560'))
out, title, a, b, speed, strip, P = (sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]),
                                     float(sys.argv[5]), sys.argv[6], json.loads(sys.argv[7]))
GC = int(os.environ.get('GRID_COLS', '0')) or len(P)   # panels per row (TPPC unified campaign: 7 panels in 4 + 3)
W = PW * GC


def esc(t):
    return t.replace('\\', '\\\\').replace(':', '\\:').replace("'", "’").replace('%', '\\%')


def anchor(raw, t0):
    Ls = open(raw + '.clock').read().split('\n')
    w0 = float(Ls[0].split()[1])
    C = np.array([[float(x) for x in l.split()] for l in Ls[1:] if l.strip()])
    bb, aa = np.polyfit(C[:, 0], C[:, 1], 1)
    return ((t0 - aa) / bb - w0) * FPS


n = int(round((b - a) * FPS))
inputs, parts, sync = [], [], {}
TXT = out[:-4] + '_txt'                      # literal texts via textfile + expansion=none ('%' would break drawtext)
os.makedirs(TXT, exist_ok=True)


def tfile(name, text):
    f = os.path.join(TXT, name)
    open(f, 'w').write(text)
    return f

for i, p in enumerate(P):
    pre = json.load(open(p['raw'] + '.prep.json'))
    k0 = int(round(anchor(p['raw'], pre['t0'] + a)))
    sync[p['label']] = dict(raw=p['raw'], t0=pre['t0'], window=[a, b], anchor_frame=k0)
    inputs += ['-i', p['raw'] + '.mkv']
    parts.append(
        f"[{i}:v]crop=950:590:0:49,trim=start_frame={k0}:end_frame={k0 + n},setpts=PTS-STARTPTS"
        + (f"[b{i}];[ov{i}]setpts=PTS-STARTPTS[o{i}];[b{i}][o{i}]overlay=0:0:eof_action=pass," if p.get('overlay') else ',')
        + f"scale={PW}:{PH - 46},"
        f"setsar=1,pad={PW}:{PH}:0:24:black,"
        f"drawtext=fontfile={FONT}:textfile={tfile(f'label{i}.txt', p['label'])}:expansion=none:x=8:y=4:fontsize=15:"
        f"fontcolor={p.get('colour', 'white')},"
        f"drawtext=fontfile={FONT}:textfile={tfile(f'sum{i}.txt', p.get('summary', ''))}:expansion=none:x=6:y=h-18:"
        f"fontsize={SF}:fontcolor=white,"
        f"drawtext=fontfile={FONT}:text='t = %{{eif\\:trunc({a}+n/{FPS})\\:d}}.%{{eif\\:mod(trunc(({a}+n/{FPS})*10),10)\\:d}} s':"
        f"x=w-tw-8:y=30:fontsize=16:fontcolor=white:box=1:boxcolor=black@0.5[v{i}]")
k = len(P)
for i, p in enumerate(P):                     # optional arrow overlays (RGBA, frame j <-> episode time a + j/FPS)
    if p.get('overlay'):
        parts[i] = f'[{k}:v]format=rgba[ov{i}];' + parts[i]
        inputs += ['-i', p['overlay']]
        k += 1
inputs += ['-loop', '1', '-i', strip]
dur = b - a
X0, AW = 0.07 * W, 0.91 * W
NR = -(-len(P) // GC)
rows_fc, pads = [], []
for r_ in range(NR):
    ids = [f'[v{i}]' for i in range(r_ * GC, min(len(P), (r_ + 1) * GC))]
    for j in range(GC - len(ids)):
        pads.append(f'color=c=black:s={PW}x{PH}:r={FPS}:d={(b - a):.3f}[pad{r_}_{j}]')
        ids.append(f'[pad{r_}_{j}]')
    rows_fc.append(''.join(ids) + (f'hstack=inputs={GC}[row{r_}]' if GC > 1 else f'null[row{r_}]'))
top = (';'.join(pads + rows_fc) + ';' + (''.join(f'[row{r_}]' for r_ in range(NR)) + f'vstack=inputs={NR}[top]'
                                          if NR > 1 else '[row0]null[top]'))
fc = (';'.join(parts) + ';' + top + ';'
      f"[{k}:v]scale={W}:{SH},trim=duration={dur},setpts=PTS-STARTPTS,format=yuv420p[s];"
      f"color=c=white:s=2x{int(SH * 0.92)}:r={FPS}[c];"
      f"[s][c]overlay=x='{X0}+t/{dur}*{AW}':y={int(SH * 0.02)}:shortest=1[sc];"
      f"[top][sc]vstack=inputs=2,pad=iw:ih+30:0:30:black,"
      f"drawtext=fontfile={FONT}:textfile={tfile('title.txt', title)}:expansion=none:x=10:y=6:fontsize={16 if W >= 1800 else 13}:"
      f"fontcolor=#ffbf00,"
      f"setpts={1 / speed}*PTS,fps={FPS}[v]")
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error'] + inputs + ['-filter_complex', fc, '-map', '[v]',
                '-c:v', 'libx264', '-preset', 'medium', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
                out], check=True)
json.dump(sync, open(out[:-4] + '_sync.json', 'w'), indent=1)
print(out)
