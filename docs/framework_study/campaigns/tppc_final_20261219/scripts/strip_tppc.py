#!/usr/bin/env python3
"""TPPC unified campaign: annotation strip under an N-panel comparison (IN THE CONTAINER, matplotlib).
Rows (episode time on x, one colour per configuration):
  1 truth obstacle clearance (min over control points) with d_safe = 0.10 m; below d_safe shaded
  2 geometric contouring error (hand to nominal circle, solid) and time-indexed tracking error (dashed), 5 cm band
  3 effective forward progress: cumulative on-path forward advance [laps] (reference dotted)
  4 TPPC engagement w (CBFDIAG; B has none: TPPC is off)
  5 relative tangential speed v_t = t̂ᵀ(J_p q̇ − v_o) of the TPPC control point (CBFDIAG), v_c = 0.25 m/s dotted
  6 circulation residual e = achieved − demanded tangential acceleration [m/s²] (v3 / v4 / v5, study log);
    e < 0: demand not met (v3 / v5 slack binding), e > 0: exceeded (v4 pulls it back)
  7 QP: full solve (0) / fallback (1)
Axes span x in [0.07 W, 0.98 W] exactly (compose3.py moves the cursor over that span).
usage: strip_tppc.py <out.png> <W> <H> <a> <b> <label|colour|series.npz|circ.npz or -> ...
"""
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out, W, H, a, b = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
S = [x.split('|') for x in sys.argv[6:]]
dpi = 100
fig, ax = plt.subplots(7, 1, figsize=(W / dpi, H / dpi), dpi=dpi, sharex=True,
                       gridspec_kw=dict(left=0.07, right=0.98, top=0.97, bottom=0.06, hspace=0.12))
fig.patch.set_facecolor('black')
for x in ax:
    x.set_facecolor('#111111'); x.tick_params(colors='white', labelsize=7)
    for s in x.spines.values():
        s.set_color('#888888')
    x.grid(color='#333333', lw=0.5)
for k, spec in enumerate(S):
    lab, colr, f = spec[:3]
    z = np.load(f)
    t = z['t']; w = (t >= a) & (t <= b)
    ax[0].plot(t[w], z['gmin'][w], color=colr, lw=1.2, label=lab)
    below = z['gmin'] < 0.10
    if np.any(below & w):
        ax[0].fill_between(t[w], 0, 0.6, where=below[w], color=colr, alpha=0.25, lw=0)
    ax[1].plot(t[w], z['off'][w], color=colr, lw=1.1)
    ax[1].plot(t[w], z['track'][w], color=colr, lw=0.7, ls='--')
    th, thd = z['th'], z['thd']
    dirn = np.sign(thd[-1] - thd[0]) or 1.0
    dth = np.diff(th, prepend=th[0]) * dirn
    on = z['off'] < 0.05
    prog = np.cumsum(np.where(on, np.clip(dth, 0, None), 0.0)) / (2 * np.pi)
    ax[2].plot(t[w], prog[w], color=colr, lw=1.2)
    if k == 0:
        ax[2].plot(t[w], np.abs(thd[w] - thd[0]) / (2 * np.pi), color='white', lw=0.8, ls=':', label='reference')
    if len(z['t_tppc']):
        wt = (z['t_tppc'] >= a) & (z['t_tppc'] <= b)
        ax[3].plot(z['t_tppc'][wt], z['tppc'][wt], color=colr, lw=1.0, drawstyle='steps-post')
        if 'tppc_vt' in z.files:
            act = z['tppc'] > 1e-3
            vt = np.where(act, z['tppc_vt'], np.nan)
            ax[4].plot(z['t_tppc'][wt], vt[wt], color=colr, lw=0.9)
    if len(spec) > 3 and spec[3] not in ('-', ''):
        c = np.load(spec[3])
        tc = c['t']; wc = (tc >= a) & (tc <= b) & (c['active'] == 1)
        ax[5].plot(tc[wc], c['resid'][wc], '.', color=colr, ms=1.5)
    ts, lv = z['t_status'], z['level']
    ws = (ts >= a) & (ts <= b)
    ax[6].plot(ts[ws], (lv[ws] > 0).astype(float) + 0.05 * k, color=colr, lw=1.0, drawstyle='steps-post')
ax[0].axhline(0.10, color='#ff4040', lw=1.0, ls='--')
ax[0].text(a, 0.105, ' d_safe 0.10 m', color='#ff6060', fontsize=7, va='bottom')
ax[0].set_ylim(0, 0.45); ax[0].set_ylabel('clearance [m]', color='white', fontsize=7)
ax[1].axhline(0.05, color='#aaaaaa', lw=0.8, ls=':')
ax[1].set_ylim(0, 0.6); ax[1].set_ylabel('path err [m]\n(— contour, -- time)', color='white', fontsize=6)
ax[2].set_ylabel('on-path\nprogress [laps]', color='white', fontsize=7)
ax[3].set_ylim(-0.05, 1.1); ax[3].set_ylabel('TPPC w', color='white', fontsize=7)
ax[4].axhline(0.25, color='#aaaaaa', lw=0.8, ls=':')
ax[4].set_ylim(-0.6, 0.8); ax[4].set_ylabel('v_t [m/s]\n(v_c 0.25 ..)', color='white', fontsize=6)
ax[5].axhline(0.0, color='#aaaaaa', lw=0.8, ls=':')
ax[5].set_ylim(-3.0, 3.0); ax[5].set_ylabel('circ. resid.\ne [m/s²] (v3-5)', color='white', fontsize=6)
ax[6].set_ylim(-0.1, 1.5); ax[6].set_yticks([0, 1]); ax[6].set_yticklabels(['QP', 'fallback'])
ax[-1].set_xlim(a, b); ax[-1].set_xlabel('sim time in episode [s]', color='white', fontsize=7)
leg = ax[0].legend(loc='upper right', fontsize=7, ncol=len(S), facecolor='black', edgecolor='#666666')
for txt in leg.get_texts():
    txt.set_color('white')
fig.savefig(out, facecolor='black')
print(out)
