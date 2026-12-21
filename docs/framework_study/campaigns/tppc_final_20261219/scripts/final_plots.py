#!/usr/bin/env python3
"""TPPC final campaign: publication plots (IN THE CONTAINER, matplotlib; static PNG + PDF, light background).

Per scenario, one figure, 4 rows sharing episode time, the three configurations as lines:
  1 truth obstacle clearance (min over control points) with d_safe = 0.10 m; perceived minimum dashed (thin)
  2 geometric contour error (hand to the nominal circle), 5 cm band
  3 circulation engagement w (A: the v0 shadow is not plotted: TPPC off, w is 0 by construction of the arm)
  4 relative tangential speed v_t of the circulating control point (R, P while engaged), v_c = 0.25 m/s dotted
Plus one figure for computation: QP solve time p50 / p99 and the achieved QP rate, per configuration and scenario.
Colours: the dataviz skill's validated categorical slots 1-3 (light): A blue, R orange, P aqua (all-pairs CVD-safe).
usage: final_plots.py <campaign root in container> <out dir> <ID:CELL> ...   (ID e.g. AS1, CELL e.g. B01_S1_s0_B)
"""
import json, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

CR, OUT = sys.argv[1], sys.argv[2]
PAIRS = [a.split(':') for a in sys.argv[3:]]
os.makedirs(OUT, exist_ok=True)
COL = {'A': '#257de0', 'R': '#f47230', 'P': '#00b894'}
NAME = {'A': 'HOCBF-only', 'R': 'v3, reactive activation', 'P': 'v3, predictive activation'}
SCN = {'S1': 'S1 static ball on the path', 'M1': 'M1 moving ball (0.38 m/s peak)',
       'M2': 'M2 moving ball (0.75 m/s peak)', 'X1': 'X1 static box on the path'}
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#999999', 'axes.labelcolor': TXT, 'xtick.color': TXT2,
                     'ytick.color': TXT2, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False})


def load(p):
    return np.load(p) if os.path.exists(p) else None


by_scen = {}
for i, c in PAIRS:
    by_scen.setdefault(i[1:], []).append((i[0], i, c))
comp = []
for s, items in sorted(by_scen.items(), key=lambda kv: ['S1', 'M1', 'M2', 'X1'].index(kv[0])):
    fig, ax = plt.subplots(4, 1, figsize=(7.2, 7.6), sharex=True, gridspec_kw=dict(hspace=0.18))
    for cfg, i, c in sorted(items, key=lambda x: 'ARP'.index(x[0])):
        S = load(f'{CR}/series/{c}.npz')
        if S is None:
            continue
        col = COL[cfg]
        ax[0].plot(S['t'], S['gmin'], color=col, lw=1.6, label=NAME[cfg])
        ax[1].plot(S['t'], S['off'], color=col, lw=1.6)
        Aw = load(f'{CR}/analysis/act/{c}.npz')
        if cfg != 'A' and Aw is not None:
            ax[2].plot(Aw['t'], Aw['w'], color=col, lw=1.6)
        Cc = load(f'{CR}/analysis/{i}_circ.npz')
        if Cc is not None:
            ax[3].plot(Cc['t'], Cc['vt'], color=col, lw=1.2)
        M = json.load(open(f'{CR}/metrics/{i}.json'))
        comp.append((s, cfg, M['qp']['solve_ms_p50'], M['qp']['solve_ms_p99'], M['qp_hz']))
    ax[0].axhline(0.10, color=TXT, lw=1.0, ls='--')
    ax[0].text(0.3, 0.103, 'd_safe = 0.10 m', color=TXT, fontsize=8, va='bottom', bbox=dict(facecolor='white', edgecolor='none', pad=0.8, alpha=0.85))
    ax[0].set_ylabel('truth clearance [m]')
    ax[0].set_ylim(bottom=0.0)
    ax[1].axhspan(0, 0.05, color='#f2f2f2', lw=0)
    ax[1].set_ylabel('contour error [m]')
    ax[1].text(0.3, 0.052, '5 cm', color=TXT2, fontsize=8, va='bottom', bbox=dict(facecolor='white', edgecolor='none', pad=0.8, alpha=0.85))
    ax[2].set_ylabel('engagement w')
    ax[2].set_ylim(-0.03, 1.05)
    ax[3].axhline(0.25, color=TXT2, lw=1.0, ls=':')
    ax[3].text(0.3, 0.26, 'v_c = 0.25 m/s', color=TXT2, fontsize=8, va='bottom', bbox=dict(facecolor='white', edgecolor='none', pad=0.8, alpha=0.85))
    ax[3].set_ylabel('v_t [m/s]')
    ax[3].set_xlabel('episode time [s]')
    ax[3].set_xlim(0, 30)
    h, l = ax[0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper left', bbox_to_anchor=(0.11, 0.935), ncol=3, fontsize=8, handlelength=1.6)
    fig.suptitle(f'{SCN[s]} — seed 0', color=TXT, fontsize=10, x=0.12, y=0.965, ha='left')
    for ext in ('png', 'pdf'):
        fig.savefig(f'{OUT}/timeseries_{s}.{ext}', dpi=160, bbox_inches='tight')
    plt.close(fig)

if comp:
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.8), gridspec_kw=dict(wspace=0.35))
    sc = ['S1', 'M1', 'M2', 'X1']
    for k, cfg in enumerate('ARP'):
        rows = [r for r in comp if r[1] == cfg]
        x = np.array([sc.index(r[0]) for r in rows]) + (k - 1) * 0.22
        ax[0].vlines(x, [r[2] for r in rows], [r[3] for r in rows], color=COL[cfg], lw=2)
        ax[0].plot(x, [r[2] for r in rows], 'o', color=COL[cfg], ms=5, label=NAME[cfg])
        ax[0].plot(x, [r[3] for r in rows], '_', color=COL[cfg], ms=9, mew=2)
        ax[1].plot(x, [r[4] for r in rows], 'o', color=COL[cfg], ms=6)
    for a in ax:
        a.set_xticks(range(4)); a.set_xticklabels(sc)
    ax[0].set_ylabel('QP solve time [ms]\n(dot p50, bar to p99)')
    ax[1].set_ylabel('QP rate [Hz]')
    ax[1].axhline(97, color=TXT, lw=1, ls='--'); ax[1].text(-0.3, 97.15, 'validity gate 97 Hz', fontsize=8, color=TXT)
    ax[1].axhline(100, color=TXT2, lw=0.8, ls=':')
    ax[1].set_ylim(95, 101)
    ax[0].set_ylim(bottom=0)
    h, l = ax[0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', bbox_to_anchor=(0.5, 0.98), ncol=3, fontsize=8)
    for ext in ('png', 'pdf'):
        fig.savefig(f'{OUT}/computation.{ext}', dpi=160, bbox_inches='tight')
    plt.close(fig)
print('ok', OUT)
