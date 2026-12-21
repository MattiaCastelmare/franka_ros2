#!/usr/bin/env python3
"""TPPC unified campaign: summary dot plots (HOST). Small multiples, one metric per panel, configurations on the y axis,
S1 (blue) and M1 (orange) as two marks. Reads analysis/summary.csv -> analysis/plots/summary.png
usage: python3 -I plot_summary.py
"""
import csv, os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R = list(csv.DictReader(open(os.path.join(DOC, 'analysis', 'summary.csv'))))
ORDER = ['B', 'V0', 'V1', 'V2', 'V3', 'V4', 'V5']
NAMES = {'B': 'B  HOCBF only', 'V0': 'V0  bias', 'V1': 'V1  hist. row', 'V2': 'V2  hist. rollout*', 'V3': 'V3  row',
         'V4': 'V4  objective', 'V5': 'V5  task row'}
SC = {'S1': ('#257de0', 'o', 'S1 static'), 'M1': ('#f47230', 's', 'M1 moving')}
PAN = [('min_gap', 'min truth clearance [m]', 0.10, 'd_safe'), ('cont_rms', 'contour RMS to path [m]', None, None),
       ('on5', 'time within 5 cm of path', None, None), ('prog', 'on-path progress ratio', None, None),
       ('geo_in_max', 'max depth toward base [m]', None, None), ('geo_arc_skip', 'free arc skipped [deg]', None, None)]
INK, INK2, GRID = '#1f1f1f', '#6b6b6b', '#e6e6e6'
fig, axs = plt.subplots(2, 3, figsize=(13, 6.6), dpi=130, sharey=True)
for ax, (k, title, ref, rlab) in zip(axs.flat, PAN):
    for sk, (col, mk, lab) in SC.items():
        for j, c in enumerate(ORDER):
            row = next((r for r in R if r['config'] == c and r['scenario'] == sk), None)
            if not row or row[k] in ('', 'None'):
                continue
            ax.plot(float(row[k]), j + (-0.12 if sk == 'S1' else 0.12), mk, color=col, ms=8, mec='white', mew=1.5,
                    label=lab if j == 0 else None)
    if ref is not None:
        ax.axvline(ref, color=INK2, lw=1, ls='--'); ax.text(ref, -0.75, f' {rlab}', color=INK2, fontsize=8)
    ax.set_title(title, fontsize=10, color=INK, loc='left')
    ax.set_yticks(range(len(ORDER))); ax.set_yticklabels([NAMES[c] for c in ORDER], fontsize=9, color=INK)
    ax.set_ylim(len(ORDER) - 0.5, -0.9)
    ax.grid(axis='x', color=GRID, lw=0.8); ax.set_axisbelow(True)
    for s in ('top', 'right', 'left'):
        ax.spines[s].set_visible(False)
    ax.spines['bottom'].set_color('#bbbbbb'); ax.tick_params(colors=INK2, labelsize=8)
axs.flat[0].legend(loc='lower right', fontsize=8, frameon=False)
fig.suptitle('TPPC unified campaign (REF_TPPC_NO_LINK_SPEED, seed 0): one run per point; '
             'REF run-to-run spread ≈ 1.5/2.8 cm contour RMS, 5/8 pts within-5 cm (S1/M1)', fontsize=9.5, color=INK2,
             x=0.01, ha='left')
fig.text(0.01, 0.005, '* V2 ran at 87–89 Hz (below the 97 Hz gate; its selector cost). Clearance: lower is worse; '
         'contour RMS / depth / skipped arc: lower is better; within 5 cm / progress: higher is better.',
         fontsize=8, color=INK2)
fig.tight_layout(rect=(0, 0.03, 1, 0.95))
out = os.path.join(DOC, 'analysis', 'plots', 'summary.png')
fig.savefig(out, facecolor='white'); print(out)
