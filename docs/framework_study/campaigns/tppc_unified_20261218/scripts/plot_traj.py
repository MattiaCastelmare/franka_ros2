#!/usr/bin/env python3
"""TPPC unified campaign: hand trajectories per configuration (IN THE CONTAINER, matplotlib). Small multiples, one
column per configuration. Row 1: front view (y, z) = the task plane, nominal circle dashed; row 2: top view (y, x),
the task plane x = 0.4 dashed, the robot base at x = 0 (lower x = toward the base). The ball's truth positions in grey.
usage: plot_traj.py <out.png> <scenario label> <label|cell_dir|series.npz> ...
"""
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out, scen, specs = sys.argv[1], sys.argv[2], [s.split('|') for s in sys.argv[3:]]
C, R = np.array([0.4, 0.0, 0.45]), 0.25
INK, INK2 = '#1f1f1f', '#6b6b6b'
fig, axs = plt.subplots(2, len(specs), figsize=(2.3 * len(specs), 5.2), dpi=130)
ph = np.linspace(0, 2 * np.pi, 200)
for j, (lab, cell, ser) in enumerate(specs):
    z = np.load(ser); H = z['H']
    tr = np.load(cell + '/truth.npz', allow_pickle=True); P = tr['p'][:, 0]; P = P[np.linalg.norm(P[:, :2], axis=1) > 0.05]   # drop the pre-placement pose
    a, b = axs[0, j], axs[1, j]
    a.plot(C[1] + R * np.cos(ph), C[2] + R * np.sin(ph), '--', color=INK2, lw=1)
    a.plot(P[::50, 1], P[::50, 2], 'o', color='#9e9e9e', ms=4, alpha=0.5, mew=0)
    a.plot(H[:, 1], H[:, 2], color='#257de0', lw=0.9)
    b.axhline(0.4, ls='--', color=INK2, lw=1); b.axhline(0.0, color=INK2, lw=0.6)
    b.text(-0.55, 0.01, 'base x = 0', fontsize=6, color=INK2)
    b.plot(P[::50, 1], P[::50, 0], 'o', color='#9e9e9e', ms=4, alpha=0.5, mew=0)
    b.plot(H[:, 1], H[:, 0], color='#257de0', lw=0.9)
    a.set_title(lab, fontsize=8.5, color=INK)
    for ax, (xl, yl) in ((a, ((-0.6, 0.6), (0.0, 1.0))), (b, ((-0.6, 0.6), (-0.5, 0.75)))):
        ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_aspect('equal')
        ax.tick_params(labelsize=6, colors=INK2)
        for s in ax.spines.values():
            s.set_color('#bbbbbb')
    if j == 0:
        a.set_ylabel('front view: z [m]', fontsize=7, color=INK); b.set_ylabel('top view: x [m]', fontsize=7, color=INK)
    a.set_xlabel('y [m]', fontsize=7, color=INK2); b.set_xlabel('y [m]', fontsize=7, color=INK2)
fig.suptitle(f'{scen}: hand path over the 30 s episode (blue), nominal circle / task plane dashed, ball truth grey',
             fontsize=9, color=INK2, x=0.01, ha='left')
fig.tight_layout(rect=(0, 0, 1, 0.95))
fig.savefig(out, facecolor='white'); print(out)
