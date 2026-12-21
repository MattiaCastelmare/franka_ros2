#!/usr/bin/env python3
"""Cleanup 2026-12-20, step D4b: delete container copies of campaigns, one explicit directory at a time.

For each directory d of D4_dirs_only.txt (and the loose /home/user files, pseudo-entry '(files)'):
  1. re-hash d INSIDE the container now; the file set and every hash must equal the S1 fresh list;
  2. every file must be accounted for, re-verified NOW:
       covered      -> its host copy re-hashed now and equal,
       residual     -> its copy in cleanup_20261219/container_residual re-hashed now and equal,
       video        -> a host copy exists (deleted later by the same video policy; recorded);
  3. only then: `rm -rf /home/user/<d>` (explicit path) or `rm -f` the explicit loose files;
  4. manifest rows (one per file) + done list (resumable: done dirs are skipped).
Protected and never touched: tppc_final_20261219, tppc_unified_20261218, .local, .ros, .ignition, .cache.
"""
import datetime, hashlib, os, subprocess, sys

C = os.path.expanduser('~/franka_baseline_evidence/cleanup_20261219')
L, EV, RES = f'{C}/logs', os.path.expanduser('~/franka_baseline_evidence'), f'{C}/container_residual'
MAN = f'{C}/TPPC_CLEANUP_MANIFEST.tsv'
DONE = f'{L}/D4b_done.txt'
PROTECT = {'tppc_final_20261219', 'tppc_unified_20261218', '.local', '.ros', '.ignition', '.cache', '', '.', '..'}


def rel(p):
    return p[2:] if p.startswith('./') else p


def hfile(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 22), b''):
            h.update(b)
    return h.hexdigest()


def dex(cmd):
    return subprocess.run(['docker', 'exec', 'franka_ros2', 'bash', '-c', cmd], capture_output=True, text=True)


old = {}
for l in open(f'{L}/S1_container_fresh.sha'):
    h, p = l.rstrip('\n').split('  ', 1); old[rel(p)] = h
size = {}
for l in open(f'{L}/S1_container_sizes.tsv'):
    s, p = l.rstrip('\n').split('\t', 1); size[rel(p)] = int(s)
cov = {}
for l in open(f'{L}/D4_covered.tsv'):
    p, h, s, hp = l.rstrip('\n').split('\t'); cov[p] = ('covered', hp)
for l in open(f'{L}/D4_video.tsv'):
    p, h, s, hp = l.rstrip('\n').split('\t'); cov[p] = ('video', hp)
for p in open(f'{L}/D4_residual.txt').read().split('\n'):
    if p:
        cov[p] = ('residual', 'cleanup_20261219/container_residual/' + p)
done = set(open(DONE).read().split('\n')) if os.path.exists(DONE) else set()
if not os.path.exists(MAN):
    with open(MAN, 'w') as f:
        f.write('time\top\tlocation\tpath\treplacement_or_copy\tsha256\tbytes\treason\tverification\n')
entries = [d for d in open(f'{L}/D4_dirs_only.txt').read().split('\n') if d] + ['(files)']
freed = 0
for d in entries:
    if d in done:
        continue
    assert d not in PROTECT and '/' not in d and '*' not in d, d
    if d == '(files)':
        files = sorted(p for p in old if '/' not in p)
        r = dex('cd /home/user && for f in ' + ' '.join(files) + '; do sha256sum "$f"; done')
    else:
        files = sorted(p for p in old if p.startswith(d + '/'))
        r = dex(f'cd /home/user && find {d} -type f -print0 | xargs -0 -r sha256sum')
    now = {}
    for l in r.stdout.splitlines():
        h, p = l.split('  ', 1); now[rel(p)] = h
    problems = []
    if set(now) != set(files):
        problems.append(f'file set changed: +{len(set(now) - set(files))} -{len(set(files) - set(now))}')
    rows = []
    for p in files:
        h = now.get(p)
        if h != old[p]:
            problems.append(f'hash changed {p}'); continue
        kind, hp = cov[p]
        if kind == 'covered':
            ok = os.path.exists(os.path.join(EV, hp)) and hfile(os.path.join(EV, hp)) == h
        elif kind == 'residual':
            ok = hfile(os.path.join(EV, hp)) == h
        else:
            ok = os.path.exists(os.path.join(EV, hp))
        if not ok:
            problems.append(f'coverage failed {p} -> {hp}'); continue
        rows.append((p, hp, h, size.get(p, 0), kind))
    t = datetime.datetime.now().isoformat(timespec='seconds')
    if problems:
        print(f'SKIP {d}: {problems[:3]}', flush=True)
        with open(f'{L}/D4b_skipped.txt', 'a') as f:
            f.write(f'{t}\t{d}\t{problems[:5]}\n')
        continue
    if d == '(files)':
        rr = dex('cd /home/user && rm -f -- ' + ' '.join(files))
    else:
        rr = dex(f'rm -rf -- /home/user/{d}')
    gone = dex(f'test -e /home/user/{d} && echo EXISTS' if d != '(files)' else
               'cd /home/user && ls ' + ' '.join(files) + ' 2>/dev/null').stdout.strip()
    status = 'deleted_verified' if (rr.returncode == 0 and not gone) else f'DELETE_FAILED rc={rr.returncode}'
    reason = {'covered': 'D4 container copy; byte-identical host copy kept',
              'residual': 'D4 container-only file; copied to host and verified before deletion',
              'video': 'D4 container copy of a historical render removed by the video policy'}
    with open(MAN, 'a') as f:
        for p, hp, h, s, kind in rows:
            f.write(f'{t}\tDELETE\tcontainer:/home/user\t{p}\t~/franka_baseline_evidence/{hp}\t{h}\t{s}\t{reason[kind]}\t{status}\n')
    with open(DONE, 'a') as f:
        f.write(d + '\n')
    freed += sum(r[3] for r in rows)
    print(f'{t} {d}: {len(rows)} files, {sum(r[3] for r in rows) / 1e9:.2f} GB, {status}', flush=True)
print(f'total freed (logical) {freed / 1e9:.2f} GB')
