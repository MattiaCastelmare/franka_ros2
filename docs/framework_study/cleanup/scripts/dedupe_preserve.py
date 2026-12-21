#!/usr/bin/env python3
"""Cleanup 2026-12-20, step D5: remove container_preserve_20261201 copies of files that are kept, byte-identical,
in a campaign directory cited by the documentation (refactor_*, baseline_f708991, cbf_reactivity/*).

Works after T2: a file may now be stored as <name>.zst. Identity is checked on CONTENT: sha256 of the raw file, or of
`zstd -dc` for a .zst, must equal the S1 hash on BOTH sides, re-computed immediately before deletion.
usage: dedupe_preserve.py plan    -> logs/D5_plan.tsv (read-only)
       dedupe_preserve.py run     -> deletes the preserve copies, manifest rows, CLEANUP_MAP_D5.tsv in the preserve
"""
import collections, datetime, hashlib, os, subprocess, sys

EV = os.path.expanduser('~/franka_baseline_evidence')
C = f'{EV}/cleanup_20261219'
L, MAN = f'{C}/logs', f'{C}/TPPC_CLEANUP_MANIFEST.tsv'
P = 'container_preserve_20261201/'


def content_sha(path):
    """sha256 of the logical content of path or path.zst; None if neither exists."""
    h = hashlib.sha256()
    if os.path.isfile(path):
        with open(path, 'rb') as f:
            for b in iter(lambda: f.read(1 << 22), b''):
                h.update(b)
        return h.hexdigest(), path
    if os.path.isfile(path + '.zst'):
        pr = subprocess.Popen(['zstd', '-dc', '-q', path + '.zst'], stdout=subprocess.PIPE)
        for b in iter(lambda: pr.stdout.read(1 << 22), b''):
            h.update(b)
        return (h.hexdigest() if pr.wait() == 0 else None), path + '.zst'
    return None, None


if sys.argv[1] == 'plan':
    gone = set()
    for l in open(MAN):
        f = l.split('\t')
        if len(f) > 8 and f[1] == 'DELETE' and f[2].startswith('host'):
            gone.add(f[3])
    host = {}
    for l in open(f'{L}/S1_host_fresh.sha'):
        h, p = l.rstrip('\n').split('  ', 1)
        p = p[2:]
        if p not in gone:
            host[p] = h
    outside = collections.defaultdict(list)
    for p, h in host.items():
        if not p.startswith(P) and not p.startswith('cleanup_20261219/'):
            outside[h].append(p)
    rows = []
    for p, h in sorted(host.items()):
        if p.startswith(P + 'home_user/') and outside.get(h):
            rows.append(f"{p}\t{h}\t{sorted(outside[h], key=len)[0]}")
    open(f'{L}/D5_plan.tsv', 'w').write('\n'.join(rows) + '\n')
    print('D5 plan', len(rows))
    sys.exit()

done = set(open(f'{L}/D5_done.txt').read().split('\n')) if os.path.exists(f'{L}/D5_done.txt') else set()
n = nb = bad = 0
with open(MAN, 'a') as man, open(f'{L}/D5_done.txt', 'a') as dl, open(f'{EV}/{P}CLEANUP_MAP_D5.tsv', 'a') as mp:
    for l in open(f'{L}/D5_plan.tsv'):
        if not l.strip():
            continue
        p, h, cp = l.rstrip('\n').split('\t')
        if p in done:
            continue
        t = datetime.datetime.now().isoformat(timespec='seconds')
        hp, real_p = content_sha(os.path.join(EV, p))
        hc, real_c = content_sha(os.path.join(EV, cp))
        if hp != h or hc != h:
            man.write(f'{t}\tDELETE\thost:~/franka_baseline_evidence\t{p}\t{cp}\t{h}\t0\tD5 preserve duplicate\tSKIPPED_verification_failed\n')
            bad += 1
            continue
        s = os.path.getsize(real_p)
        os.remove(real_p)
        rel_p, rel_c = os.path.relpath(real_p, EV), os.path.relpath(real_c, EV)
        man.write(f'{t}\tDELETE\thost:~/franka_baseline_evidence\t{rel_p}\t{rel_c}\t{h}\t{s}\t'
                  f'D5 container_preserve copy; identical content kept at the cited campaign path\tdeleted_verified\n')
        mp.write(f'{os.path.relpath(real_p, EV + "/" + P)}\t{rel_c}\t{h}\n')
        dl.write(p + '\n')
        n += 1; nb += s
print(f'D5: deleted {n} files, {nb / 1e9:.3f} GB on disk; skipped {bad}')
