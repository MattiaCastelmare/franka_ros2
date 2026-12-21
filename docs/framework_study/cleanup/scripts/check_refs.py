#!/usr/bin/env python3
"""Cleanup 2026-12-20: check that every evidence path cited in docs/framework_study/**/*.md still resolves.

Classes: exists | zst (compressed, restore with zstd -d) | removed_documented (in the manifest, with a replacement or
reason) | glob_or_pattern | container_path (/home/user/..., copies removed by design) | missing.
"""
import glob, os, re, sys, collections
REPO = os.path.expanduser('~/Git/franka_ros2')
EV = os.path.expanduser('~/franka_baseline_evidence')
MAN = f'{EV}/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv'
removed = set()
for l in open(MAN):
    f = l.split('\t')
    if len(f) > 3 and f[1] in ('DELETE', 'COMPRESS'):
        p = f[3]
        removed.add(os.path.normpath(p if p.startswith('/') else os.path.join(EV, p)))
rx = re.compile(r'(~/franka_baseline_evidence/[^\s`|)\'",;*<>]+|franka_simulation_experiments/sim_runs/[^\s`|)\'",;*<>]+)')
cnt = collections.Counter(); missing = collections.defaultdict(set)
for md in glob.glob(f'{REPO}/docs/framework_study/**/*.md', recursive=True):
    if '/cleanup/' in md:
        continue
    for m in rx.findall(open(md, errors='replace').read()):
        m = m.rstrip('.:')
        if any(c in m for c in '{}[]?') or m.endswith('…'):
            cnt['glob_or_pattern'] += 1; continue
        p = os.path.expanduser(m) if m.startswith('~') else os.path.join(REPO, m)
        p = os.path.normpath(p)
        if os.path.exists(p):
            cnt['exists'] += 1
        elif os.path.exists(p + '.zst'):
            cnt['zst'] += 1
        elif p in removed or any(r.startswith(p + '/') for r in ()):
            cnt['removed_documented'] += 1
        else:
            # directory fully removed? check whether manifest has files under it
            pre = p + '/'
            if any(r.startswith(pre) for r in removed):
                cnt['removed_documented'] += 1
            else:
                cnt['missing'] += 1; missing[p].add(os.path.relpath(md, REPO))
print(dict(cnt))
for p, s in sorted(missing.items()):
    print('MISSING', p, '<-', ', '.join(sorted(s))[:200])
