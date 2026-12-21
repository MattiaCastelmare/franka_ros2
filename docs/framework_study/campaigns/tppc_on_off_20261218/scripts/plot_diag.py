#!/usr/bin/env python3
"""TPPC ON vs OFF: one diagnostic figure per scenario (plan §8). Runs IN THE CONTAINER.

usage: plot_diag.py <out.png> <title> <B series.npz> <B analysis.npz> <B analysis.json> <T series.npz> <T analysis.npz>
       <T analysis.json>
Series = hc_metrics --series (truth clearance, path distance); analysis = tppc_analysis outputs.
"""
import json, sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

out, title = sys.argv[1], sys.argv[2]
Bs, Ba, Bj, Ts, Ta, Tj = (np.load(sys.argv[3]), np.load(sys.argv[4]), json.load(open(sys.argv[5])),
                          np.load(sys.argv[6]), np.load(sys.argv[7]), json.load(open(sys.argv[8])))
CB, CT = '#4fc3f7', '#ff7043'


def sm(x, k=5):
    x = np.where(np.isfinite(x), x, np.nan)
    m = np.isfinite(x)
    if m.sum() < k:
        return x
    y = np.convolve(np.where(m, x, 0.0), np.ones(k) / k, 'same') / np.maximum(
        np.convolve(m.astype(float), np.ones(k) / k, 'same'), 1e-9)
    return np.where(m, y, np.nan)


fig, ax = plt.subplots(5, 1, figsize=(15, 14), sharex=True,
                       gridspec_kw=dict(height_ratios=[1, 1, 0.7, 1.4, 1.4]))
for a in ax:
    for j, c in ((Bj, CB), (Tj, CT)):
        for e in j['encounters']:
            a.axvspan(e['t0'], e['t1'], color=c, alpha=0.06)
ax[0].plot(Bs['t'], Bs['gmin'], color=CB, label='B: HOCBF only')
ax[0].plot(Ts['t'], Ts['gmin'], color=CT, label='T: HOCBF + TPPC v0')
ax[0].axhline(0.10, color='r', ls='--', lw=1); ax[0].text(0.2, 0.105, 'd_safe 0.10 m', color='r', fontsize=8)
ax[0].set_ylabel('truth clearance [m]'); ax[0].set_ylim(-0.05, 0.5); ax[0].legend(loc='upper right', fontsize=8)
ax[1].plot(Bs['t'], Bs['off'], color=CB); ax[1].plot(Ts['t'], Ts['off'], color=CT)
ax[1].axhline(0.05, color='gray', ls=':', lw=1); ax[1].set_ylabel('distance to path [m]')
ax[2].plot(Ta['t'], Ta['w'], color=CT, label='T: TPPC w (applied)')
ax[2].plot(Ba['t'], Ba['w'], color=CB, ls='--', label='B: shadow w (never applied)')
ax[2].set_ylabel('TPPC w'); ax[2].set_ylim(-0.05, 1.05); ax[2].legend(loc='upper right', fontsize=8)
for k, c, lab in (('mt_nom', '#9e9e9e', 'nominal  tᵀJp q̈_nom'), ('mt_b', '#ab47bc', 'TPPC  tᵀJp b'),
                  ('mt_ref', '#ffca28', 'reference  tᵀJp q̈_ref'), ('mt_dq', '#26a69a', 'QP correction  tᵀJp Δq̈'),
                  ('mt_safe', CT, 'output  tᵀJp q̈_safe')):
    ax[3].plot(Ta['t'], sm(Ta[k]), color=c, lw=1.1, label=lab)
ax[3].axhline(0, color='k', lw=0.6); ax[3].set_ylim(-8, 8)
ax[3].set_ylabel('T: mapped tangential\nacceleration [m/s²]'); ax[3].legend(loc='upper right', fontsize=7, ncol=3)
for k, c, lab in (('mt_nom', '#9e9e9e', 'nominal'), ('mt_b', '#ab47bc', 'shadow TPPC (not applied)'),
                  ('mt_dq', '#26a69a', 'QP correction'), ('mt_safe', CB, 'output')):
    ax[4].plot(Ba['t'], sm(Ba[k]), color=c, lw=1.1, label=lab, ls='--' if k == 'mt_b' else '-')
ax[4].axhline(0, color='k', lw=0.6); ax[4].set_ylim(-8, 8)
ax[4].set_ylabel('B: mapped tangential\nacceleration [m/s²]\n(shadow tangent)'); ax[4].legend(loc='upper right',
                                                                                              fontsize=7, ncol=4)
ax[4].set_xlabel('sim time in episode [s]'); ax[4].set_xlim(0, 30)
fig.suptitle(title + '   (shaded: obstructing encounters, blue B / orange T; mapped = Jp q̈, J̇p q̇ excluded; '
             '5-tick moving average)', fontsize=10)
fig.tight_layout()
fig.savefig(out, dpi=90)
print(out)
