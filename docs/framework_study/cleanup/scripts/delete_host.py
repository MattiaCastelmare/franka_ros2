#!/usr/bin/env python3
"""Cleanup 2026-12-20: verified deletion of explicit HOST files (D1, D2, D3, video policy).

usage: delete_host.py <step> <plan.tsv>
plan.tsv rows: rel_path \t expected_sha256 \t covering_rel_path_or_- \t reason   (paths relative to
~/franka_baseline_evidence). For every row, immediately before deleting:
  - the file is re-hashed and must equal expected_sha256;
  - if a covering path is given it must exist outside the deletion plan and re-hash to the same value.
Then os.remove(the explicit file); afterwards empty directories left under the plan's roots are removed
(os.rmdir only succeeds on empty directories). Manifest row per file; done list per step (resumable).
"""
import datetime, hashlib, os, sys

EV = os.path.expanduser('~/franka_baseline_evidence')
C = f'{EV}/cleanup_20261219'
MAN, L = f'{C}/TPPC_CLEANUP_MANIFEST.tsv', f'{C}/logs'
step, plan = sys.argv[1], sys.argv[2]
PROTECT = ('cbf_reactivity/tppc_final_20261219/', 'cleanup_20261219/', 'real_robot/')


def hfile(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 22), b''):
            h.update(b)
    return h.hexdigest()


rows = [l.rstrip('\n').split('\t') for l in open(plan) if l.strip()]
targets = {r[0] for r in rows}
donef = f'{L}/{step}_done.txt'
done = set(open(donef).read().split('\n')) if os.path.exists(donef) else set()
cache = {}
n = nb = bad = 0
dirs = set()
with open(MAN, 'a') as man, open(donef, 'a') as dl:
    for p, h, cp, reason in rows:
        if p in done:
            continue
        assert not p.startswith(PROTECT) and '..' not in p, p
        t = datetime.datetime.now().isoformat(timespec='seconds')
        fp = os.path.join(EV, p)
        if not os.path.isfile(fp):
            man.write(f'{t}\tDELETE\thost:~/franka_baseline_evidence\t{p}\t{cp}\t{h}\t0\t{reason}\tSKIPPED_missing\n'); bad += 1
            continue
        s = os.path.getsize(fp)
        ok = hfile(fp) == h
        if ok and cp != '-':
            assert cp not in targets, (p, cp)
            if cp not in cache:
                cache[cp] = hfile(os.path.join(EV, cp)) if os.path.isfile(os.path.join(EV, cp)) else None
            ok = cache[cp] == h
        if not ok:
            man.write(f'{t}\tDELETE\thost:~/franka_baseline_evidence\t{p}\t{cp}\t{h}\t{s}\t{reason}\tSKIPPED_verification_failed\n'); bad += 1
            continue
        os.remove(fp)
        dirs.add(os.path.dirname(fp))
        man.write(f'{t}\tDELETE\thost:~/franka_baseline_evidence\t{p}\t{cp}\t{h}\t{s}\t{reason}\tdeleted_verified\n')
        dl.write(p + '\n'); n += 1; nb += s
# remove now-empty directories, deepest first, never above the evidence root's first two levels
for d in sorted(dirs, key=lambda x: -x.count('/')):
    while d.startswith(EV + '/') and d.count('/') > EV.count('/') + 1:
        try:
            os.rmdir(d)
        except OSError:
            break
        d = os.path.dirname(d)
print(f'{step}: deleted {n} files, {nb / 1e9:.3f} GB; skipped {bad}')
