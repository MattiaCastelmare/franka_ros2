#!/usr/bin/env python3
"""Cleanup 2026-12-20: historical video policy -> candidate list (path, size, sha256, reason). READ-ONLY.

Scope: ~/franka_baseline_evidence/cbf_reactivity/* EXCEPT tppc_final_20261219 (final campaign, untouched).
No real-robot evidence lives there (all Gazebo; checked per README).
Rules (TPPC_CLEANUP_REPORT.md §video policy):
  P1 intermediate renders: every file under a historical `videos/**/raw/` folder (per-cell screen renders .mkv,
     overlay intermediates .mov, sync .clock/.json/.npy/.txt, validation .png). The composed comparison videos
     that contain these panels are kept; where the Gazebo state logs are kept, renders are regenerable.
  P2 superseded camera / framing exports (governor_abc videos/v1_farcam, v2_midcam, v3_unequal_windows): the
     video files only (their metrics stay), README §8 calls them superseded or failed.
  P3 single-arm videos that a kept side-by-side of the same scenario contains (older A/B(/C) campaigns).
  P4 failed exports (cmd3 attempt1_stalled, attempt2_no_obstacle, attempt3_screen_grab_covered).
  P5 R10: unannotated pair renders and slow-motion cuts where the annotated full / encounters versions of the same
     pair are kept; per-cell single videos whose cell is in a kept comparison.
  P6 exact duplicates (same SHA-256) among the remaining historical videos: keep one (shortest path).
"""
import collections, os, re, sys

EV = os.path.expanduser('~/franka_baseline_evidence')
SHA = sys.argv[1]           # fresh host sha list (paths relative to EV, './...')
OUT = sys.argv[2]
VID = ('.mp4', '.mkv', '.mov', '.avi', '.webm', '.gif')
FINAL = 'cbf_reactivity/tppc_final_20261219/'

sha = {}
for line in open(SHA):
    h, p = line.rstrip('\n').split('  ', 1)
    sha[p[2:] if p.startswith('./') else p] = h
cands = {}


def add(p, reason):
    if p.startswith(FINAL) or not p.startswith('cbf_reactivity/'):
        return
    cands.setdefault(p, reason)


paths = sorted(sha)
for p in paths:
    if not p.startswith('cbf_reactivity/') or p.startswith(FINAL):
        continue
    q = p.split('/')
    if 'videos' in q and 'raw' in q[q.index('videos'):]:
        add(p, 'P1 intermediate render under videos/raw (composed video kept)')
    if '/videos/v1_farcam/' in p or '/videos/v2_midcam/' in p or '/videos/v3_unequal_windows/' in p:
        if p.endswith(VID):
            add(p, 'P2 superseded camera/framing export (README §8)')

existing = set(paths)


def sib(p, name):
    return os.path.join(os.path.dirname(p), name) in existing


for p in paths:
    b = os.path.basename(p)
    if p in cands or not p.endswith('.mp4') or p.startswith(FINAL):
        continue
    if p.startswith('cbf_reactivity/governor_abc_20261123/videos/') or p.startswith('cbf_reactivity/zone_fade_ab_20261124/videos/'):
        m = re.fullmatch(r'(S\d+e?)_[ABC]\.mp4', b)
        if m and sib(p, f'{m.group(1)}_side_by_side.mp4'):
            add(p, f'P3 single arm contained in {m.group(1)}_side_by_side.mp4')
    if p.startswith('cbf_reactivity/state_governor_shp2_20261124/videos/'):
        m = re.fullmatch(r'([ST]\d+e?)_[AB]\.mp4', b)
        if m and sib(p, f'{m.group(1)}_side_by_side_AB.mp4'):
            add(p, f'P3 single arm contained in {m.group(1)}_side_by_side_AB.mp4')
    if p.startswith('cbf_reactivity/state_governor_onoff_viz_20261125/videos/'):
        m = re.fullmatch(r'(.+)_governor_(ON|OFF)\.mp4', b)
        if m and sib(p, f'{m.group(1)}_governor_ON_vs_OFF.mp4'):
            add(p, f'P3 single arm contained in {m.group(1)}_governor_ON_vs_OFF.mp4')
    if p.startswith('cbf_reactivity/viz_p24piece_20261201/videos/'):
        m = re.fullmatch(r'(.+)_[AB]\.mp4', b)
        if m and not b.endswith('_A_vs_B.mp4') and sib(p, f'{m.group(1)}_A_vs_B.mp4'):
            add(p, f'P3 single arm contained in {m.group(1)}_A_vs_B.mp4')
    if p.startswith('cbf_reactivity/cmd3_governor_20261123/videos/'):
        if re.fullmatch(r'lab_governor_on_attempt\d_.+\.mp4', b):
            add(p, 'P4 failed export (README: stalled / no obstacle / covered screen grab)')
        elif b in ('lab_governor_on.mp4', 'lab_governor_off.mp4') and sib(p, 'lab_governor_side_by_side.mp4'):
            add(p, 'P3 single arm contained in lab_governor_side_by_side.mp4')
    if p.startswith('cbf_reactivity/r10_hocbf_terms_20261215/videos/'):
        m = re.fullmatch(r'(.+_vs_[A-Za-z0-9]+)_(seed0|moving_s0)\.mp4', b)
        if m and sib(p, f'{m.group(1)}_annotated_full.mp4'):
            add(p, f'P5 unannotated render of {m.group(1)} (annotated_full kept)')
        m = re.fullmatch(r'(.+?)_slowmo_.+\.mp4', b)
        if m and sib(p, f'{m.group(1)}_annotated_encounters.mp4'):
            add(p, f'P5 slow-motion cut of {m.group(1)} (annotated_encounters kept)')
        m = re.fullmatch(r'([ABC])_([XY]\d\d)_moving_s(\d)_.+\.mp4', b)
        if m and sib(p, f'ABC_comparison_seed{m.group(3)}.mp4'):
            add(p, f'P5 single cell contained in ABC_comparison_seed{m.group(3)}.mp4')
        single = {'NG_G01_moving_s0_REFNG.mp4': 'REF_vs_REFNOGOV', 'NS_S01_moving_s0_REFNS.mp4': 'REF_vs_REFNOSPEED',
                  'NC_N01_moving_s0_TGN.mp4': 'B_vs_BNOCAP', 'BP_Z01_moving_s0_TGP.mp4': 'B_vs_BPIECE',
                  'REF_static_onpath_s0_R01.mp4': 'REF_static', 'REF_moving_s0_G01.mp4': 'REF_moving'}
        if b in single and sib(p, f'{single[b]}_annotated_full.mp4'):
            add(p, f'P5 single cell contained in {single[b]}_annotated_full.mp4')

# P6 exact duplicates among remaining historical videos
byh = collections.defaultdict(list)
for p in paths:
    if p.startswith('cbf_reactivity/') and not p.startswith(FINAL) and p.endswith(VID) and p not in cands:
        byh[sha[p]].append(p)
for h, ps in byh.items():
    if len(ps) > 1:
        keep = sorted(ps, key=lambda x: (len(x), x))[0]
        for p in ps:
            if p != keep:
                add(p, f'P6 exact duplicate of {keep}')

with open(OUT, 'w') as f:
    for p in sorted(cands):
        f.write(f"{p}\t{os.path.getsize(os.path.join(EV, p))}\t{sha[p]}\t{cands[p]}\n")
tot = collections.Counter(); n = collections.Counter()
for p, r in cands.items():
    k = r.split()[0]; tot[k] += os.path.getsize(os.path.join(EV, p)); n[k] += 1
for k in sorted(tot):
    print(k, n[k], round(tot[k] / 1e6, 1), 'MB')
print('total', len(cands), round(sum(tot.values()) / 1e9, 3), 'GB')
