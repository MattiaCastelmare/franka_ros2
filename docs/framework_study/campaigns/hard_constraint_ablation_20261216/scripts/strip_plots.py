#!/usr/bin/env python3
"""Hard-constraint campaign videos: the annotation strip under a 3-way comparison (IN THE CONTAINER, matplotlib).
Rows (episode time on x, one colour per configuration):
  1 truth obstacle clearance (min over control points) with d_safe = 0.10 m; below d_safe shaded
  2 geometric contouring error (hand to nominal circle) with the 5 cm band, and time-indexed tracking error (dashed)
  3 effective forward progress: cumulative on-path forward advance [laps] (reference dotted)
  4 TPPC weight (CBFDIAG)
  5 QP: full solve (0) / fallback (1) per tick; markers = mathematical infeasibility (x) / numerical failure (|)
Axes span x in [0.07 W, 0.98 W] exactly (compose3.py moves the cursor over that span).
usage: strip_plots.py <out.png> <W> <H> <a> <b> <label|colour|series.npz> ...
"""
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out, W, H, a, b = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
S = [x.split('|') for x in sys.argv[6:]]
dpi = 100
fig, ax = plt.subplots(5, 1, figsize=(W / dpi, H / dpi), dpi=dpi, sharex=True,
                       gridspec_kw=dict(left=0.07, right=0.98, top=0.97, bottom=0.07, hspace=0.12))
fig.patch.set_facecolor('black')
for x in ax:
    x.set_facecolor('#111111'); x.tick_params(colors='white', labelsize=8)
    for s in x.spines.values():
        s.set_color('#888888')
    x.grid(color='#333333', lw=0.5)
for k, (lab, colr, f) in enumerate(S):
    z = np.load(f)
    t = z['t']; w = (t >= a) & (t <= b)
    ax[0].plot(t[w], z['gmin'][w], color=colr, lw=1.3, label=lab)
    below = z['gmin'] < 0.10
    if np.any(below & w):
        ax[0].fill_between(t[w], 0, 0.6, where=below[w], color=colr, alpha=0.25, lw=0)
    ax[1].plot(t[w], z['off'][w], color=colr, lw=1.2)
    ax[1].plot(t[w], z['track'][w], color=colr, lw=0.8, ls='--')
    th, thd = z['th'], z['thd']
    dirn = np.sign(thd[-1] - thd[0]) or 1.0
    dth = np.diff(th, prepend=th[0]) * dirn
    on = z['off'] < 0.05
    prog = np.cumsum(np.where(on, np.clip(dth, 0, None), 0.0)) / (2 * np.pi)
    ax[2].plot(t[w], prog[w], color=colr, lw=1.3)
    if k == 0:
        ax[2].plot(t[w], np.abs(thd[w] - thd[0]) / (2 * np.pi), color='white', lw=0.8, ls=':', label='reference')
    if len(z['t_tppc']):
        wt = (z['t_tppc'] >= a) & (z['t_tppc'] <= b)
        ax[3].plot(z['t_tppc'][wt], z['tppc'][wt], color=colr, lw=1.0, drawstyle='steps-post')
    ts, lv = z['t_status'], z['level']
    ws = (ts >= a) & (ts <= b)
    ax[4].plot(ts[ws], (lv[ws] > 0).astype(float) + 0.06 * k, color=colr, lw=1.0, drawstyle='steps-post')
    if len(z['diag_t']):
        st = z['diag_status']; td = z['diag_t']; wd = (td >= a) & (td <= b)
        mi = wd & np.isin(st, (-100, -3, 3)); nf = wd & np.isin(st, (-2, -4, -6, -7, -200, -10))
        ax[4].plot(td[mi], np.full(mi.sum(), 1.25 + 0.06 * k), 'x', color=colr, ms=3)
        ax[4].plot(td[nf], np.full(nf.sum(), 1.45 + 0.06 * k), '|', color=colr, ms=5)
ax[0].axhline(0.10, color='#ff4040', lw=1.0, ls='--')
ax[0].text(a, 0.105, ' d_safe 0.10 m', color='#ff6060', fontsize=7, va='bottom')
ax[0].set_ylim(0, 0.45); ax[0].set_ylabel('clearance [m]', color='white', fontsize=8)
ax[1].axhline(0.05, color='#aaaaaa', lw=0.8, ls=':')
ax[1].set_ylim(0, 0.6); ax[1].set_ylabel('path err [m]\n(— contour, -- time)', color='white', fontsize=7)
ax[2].set_ylabel('on-path\nprogress [laps]', color='white', fontsize=8)
ax[3].set_ylim(-0.05, 1.1); ax[3].set_ylabel('TPPC w', color='white', fontsize=8)
ax[4].set_ylim(-0.1, 1.7); ax[4].set_yticks([0, 1]); ax[4].set_yticklabels(['QP', 'fallback'])
ax[4].set_ylabel('x infeas. | num.', color='white', fontsize=7)
ax[4].set_xlim(a, b); ax[4].set_xlabel('sim time in episode [s]', color='white', fontsize=8)
leg = ax[0].legend(loc='upper right', fontsize=8, ncol=len(S), facecolor='black', edgecolor='#666666')
for txt in leg.get_texts():
    txt.set_color('white')
fig.savefig(out, facecolor='black')
print(out)
