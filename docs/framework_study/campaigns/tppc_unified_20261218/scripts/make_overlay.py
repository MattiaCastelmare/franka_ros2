#!/usr/bin/env python3
"""Arrow overlay for one panel (plan §8): at TPPC's closest control point, n̂ (cyan, 0.10 m) and t̂ (magenta,
0.15 m × w), projected with the fitted render camera (analysis/camera_calib.json). Frame j <-> episode time a + j/30.
Output: a 950x590 RGBA video (qtrle .mov) for compose3's 'overlay' key. Runs on the host.

usage: python3 -I make_overlay.py <analysis.npz> <calib.json> <a> <b> <out.mov> <label for t̂: applied|shadow>
"""
import json, os, shutil, subprocess, sys, tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib  # noqa: E402

npz, cj, a, b, out, kind = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5], sys.argv[6]
Z = np.load(npz)
C = json.load(open(cj))
F = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 13)
t = Z['t']; P, N, TH, W = Z['v_p_cp'], Z['v_n'], Z['v_t_hat'], Z['w']
D = Z['v_d_task'] if 'v_d_task' in Z.files else np.full_like(P, np.nan)   # task direction (TPPC unified)
FPS = 30
n = int(round((b - a) * FPS))
tmp = tempfile.mkdtemp()
pr = lambda X: calib.project(np.asarray(X)[None], C['f'], C['cx'], C['cy'])[0]


def arrow(d, p0, p1, col, width=3):
    d.line([tuple(p0), tuple(p1)], fill=col, width=width)
    v = p1 - p0; L = np.linalg.norm(v)
    if L < 4:
        return
    u = v / L; o = np.array([-u[1], u[0]])
    h = min(10.0, 0.35 * L)
    d.polygon([tuple(p1), tuple(p1 - h * u + 0.5 * h * o), tuple(p1 - h * u - 0.5 * h * o)], fill=col)


tcol = (255, 60, 255, 255) if kind == 'applied' else (255, 60, 255, 170)
for j in range(n):
    ts = a + j / FPS
    k = int(np.searchsorted(t, ts))
    k = min(max(k, 0), len(t) - 1)
    im = Image.new('RGBA', (950, 590), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    if abs(t[k] - ts) < 0.05 and np.all(np.isfinite(P[k])):
        p0 = pr(P[k])
        arrow(d, p0, pr(P[k] + 0.10 * N[k]), (0, 230, 255, 255))
        if W[k] > 0.05 and np.all(np.isfinite(TH[k])):
            arrow(d, p0, pr(P[k] + 0.15 * W[k] * TH[k]), tcol, width=4 if kind == 'applied' else 2)
        if W[k] > 0.05 and np.all(np.isfinite(D[k])):
            arrow(d, p0, pr(P[k] + 0.10 * D[k]), (255, 200, 40, 255), width=2)
        d.ellipse([p0[0] - 4, p0[1] - 4, p0[0] + 4, p0[1] + 4], outline=(255, 255, 255, 255), width=2)
    d.text((8, 572), 'white ○ control point   cyan n̂ (obstacle→CP)   magenta t̂·w ' + ('(TPPC, applied)' if kind == 'applied'
                                                                 else '(shadow TPPC, NOT applied)') + '   yellow task dir.',
           font=F, fill=(255, 255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0, 255))
    im.save(os.path.join(tmp, f'{j:05d}.png'))
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(FPS), '-i', os.path.join(tmp, '%05d.png'),
                '-c:v', 'qtrle', '-pix_fmt', 'argb', out], check=True)
shutil.rmtree(tmp)
print(out)
