#!/usr/bin/env python3
"""Cleanup 2026-12-20: coverage of the container delete set by SURVIVING host files. READ-ONLY.

Surviving host set = fresh host hashes minus every path scheduled for deletion on the host:
  D1 container_home_user_snapshot_20261126/, D2 sg_stage5_20261125/container_raw/ (except SHA256SUMS.txt),
  D3 sg_stage5x_20261126/container_copy/ (except 3 unique files), and the video-policy candidates.
Output per container file: covered (with one surviving host path) | video_policy (covered only by a host copy that
the video policy deletes: same rule applies to the container copy) | residual (no host copy: copy to host first).
usage: coverage.py <host.sha> <container.sha> <container_sizes.tsv> <V_candidates.tsv> <out_prefix>
"""
import collections, sys

host_sha, cont_sha, cont_sizes, vcand, out = sys.argv[1:6]
D1 = 'container_home_user_snapshot_20261126/'
D2 = 'cbf_reactivity/sg_stage5_20261125/container_raw/'
D3 = 'cbf_reactivity/sg_stage5x_20261126/container_copy/'
KEEP_IN_D = {D2 + 'SHA256SUMS.txt', D3 + 'SHA256SUMS.txt', D3 + 'tmp_20261126/jump.py',
             D3 + 'tmp_20261126/Z01_T3_s9_X_B_P24.CD.ARM.PRED_t3x.npz'}
vset = {l.split('\t', 1)[0] for l in open(vcand)}


def rel(p):
    return p[2:] if p.startswith('./') else p


host = {}
for l in open(host_sha):
    h, p = l.rstrip('\n').split('  ', 1)
    host[rel(p)] = h
surv = collections.defaultdict(list); vonly = collections.defaultdict(list)
for p, h in host.items():
    deleted = (p.startswith((D1, D2, D3)) and p not in KEEP_IN_D)
    if p in vset:
        vonly[h].append(p)
    elif not deleted:
        surv[h].append(p)
size = {}
for l in open(cont_sizes):
    s, p = l.rstrip('\n').split('\t', 1)
    size[rel(p)] = int(s)
res = collections.Counter(); nres = collections.Counter()
with open(out + '_covered.tsv', 'w') as fc, open(out + '_residual.txt', 'w') as fr, open(out + '_video.tsv', 'w') as fv:
    for l in open(cont_sha):
        h, p = l.rstrip('\n').split('  ', 1)
        p = rel(p); top = p.split('/')[0] if '/' in p else '(files)'
        if h in surv:
            fc.write(f"{p}\t{h}\t{size.get(p, -1)}\t{sorted(surv[h], key=len)[0]}\n"); k = 'covered'
        elif h in vonly:
            fv.write(f"{p}\t{h}\t{size.get(p, -1)}\t{vonly[h][0]}\n"); k = 'video'
        else:
            fr.write(p + '\n'); k = 'residual'
        res[(top, k)] += size.get(p, 0); nres[k] += 1
tot = collections.Counter()
for (t, k), v in res.items():
    tot[k] += v
print({k: (nres[k], round(tot[k] / 1e9, 3)) for k in tot})
