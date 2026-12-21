#!/usr/bin/env python3
"""Cleanup 2026-12-20, step T2: per-file lossless zstd compression of historical recordings, verified.

usage: compress.py <step> <root> [--workers N]
Selects, under <root>, regular files >= 1 MB with extension .db3 .tlog .csv .log .pkl .txt .tar .json, minus:
  - the final campaign (cbf_reactivity/tppc_final_20261219), the 4 reused unified cells and their state logs,
  - cleanup_20261219/{worktree_snapshot,logs,initial_state,manifests} and the manifest itself, real_robot/,
  - checksum lists (SHA256SUMS*), anything already .zst.
Per file: sha256(original) -> `zstd -10 --check -q -o <f>.zst <f>` -> `zstd -t` -> sha256(`zstd -dc`) must equal ->
copy the mtime -> remove the original -> manifest row (COMPRESS, original path, .zst path, original sha256, bytes
before/after, restore command). Resumable: a file whose .zst exists and whose original is gone is recorded as done;
a stale partial .zst (original still present) is rebuilt. Each root gets COMPRESSED_FILES_<step>.tsv.
"""
import concurrent.futures as cf, datetime, hashlib, os, subprocess, sys, threading

step, root = sys.argv[1], os.path.abspath(os.path.expanduser(sys.argv[2]))
workers = int(sys.argv[sys.argv.index('--workers') + 1]) if '--workers' in sys.argv else 6
EV = os.path.expanduser('~/franka_baseline_evidence')
C = f'{EV}/cleanup_20261219'
MAN, L = os.environ.get('CLEANUP_MAN', f'{C}/TPPC_CLEANUP_MANIFEST.tsv'), f'{C}/logs'
EXT = ('.db3', '.tlog', '.csv', '.log', '.pkl', '.txt', '.tar', '.json')
U = f'{EV}/cbf_reactivity/tppc_unified_20261218'
EXCL = [f'{EV}/cbf_reactivity/tppc_final_20261219/', f'{EV}/real_robot/',
        f'{C}/worktree_snapshot/', f'{C}/logs/', f'{C}/initial_state/', f'{C}/manifests/'] + \
       [f'{U}/cells/{c}/' for c in ('B01_S1_s0_B', 'B02_M1_s0_B', 'V301_S1_s0_V3', 'V302r1_M1_s0_V3')] + \
       [f'{U}/rec/{c}/' for c in ('B01', 'B02', 'V301', 'V302r1')]
lock = threading.Lock()


def sha_file(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 22), b''):
            h.update(b)
    return h.hexdigest()


def sha_stream(p):
    h = hashlib.sha256()
    pr = subprocess.Popen(['zstd', '-dc', '-q', p], stdout=subprocess.PIPE)
    for b in iter(lambda: pr.stdout.read(1 << 22), b''):
        h.update(b)
    return h.hexdigest() if pr.wait() == 0 else None


def selected(p):
    b = os.path.basename(p)
    if p == MAN or any(p.startswith(e) for e in EXCL) or b.startswith('SHA256SUMS') or not b.endswith(EXT):
        return False
    return os.path.isfile(p) and not os.path.islink(p) and os.path.getsize(p) >= 1 << 20


def one(p):
    z = p + '.zst'
    t = datetime.datetime.now().isoformat(timespec='seconds')
    s0 = os.path.getsize(p); h0 = sha_file(p); st = os.stat(p)
    r = subprocess.run(['zstd', '-10', '--check', '-q', '-f', '-o', z, p], capture_output=True)
    ok = r.returncode == 0 and subprocess.run(['zstd', '-t', '-q', z]).returncode == 0 and sha_stream(z) == h0
    if ok and sha_file(p) != h0:          # original changed during the operation: do not delete
        ok = False
    if not ok:
        if os.path.exists(z) and os.path.exists(p):
            os.remove(z)
        return (t, p, z, h0, s0, 0, 'FAILED_original_kept')
    os.utime(z, ns=(st.st_atime_ns, st.st_mtime_ns))
    os.remove(p)
    return (t, p, z, h0, s0, os.path.getsize(z), 'compressed_verified')


files = []
for dp, dn, fn in os.walk(root):
    dn[:] = [d for d in dn if not any((os.path.join(dp, d) + '/').startswith(e) for e in EXCL)]
    for f in fn:
        p = os.path.join(dp, f)
        if selected(p):
            files.append(p)
files.sort()
print(f'{step}: {len(files)} files, {sum(os.path.getsize(p) for p in files) / 1e9:.2f} GB to compress', flush=True)
tot0 = tot1 = nok = nbad = 0
listf = os.path.join(root, f'COMPRESSED_FILES_{step}.tsv')
new = not os.path.exists(listf)
with cf.ThreadPoolExecutor(workers) as ex, open(MAN, 'a') as man, open(listf, 'a') as lf:
    if new:
        lf.write('original_relpath\tcompressed_relpath\toriginal_sha256\toriginal_bytes\tcompressed_bytes\n')
    for i, res in enumerate(ex.map(one, files)):
        t, p, z, h0, s0, s1, status = res
        with lock:
            man.write(f'{t}\tCOMPRESS\t{root}\t{p}\t{z}\t{h0}\t{s0}\tT2 lossless zstd -10 of historical recording; '
                      f'restore: zstd -d --keep "{z}" (compressed_bytes={s1})\t{status}\n')
            if status == 'compressed_verified':
                lf.write(f'{os.path.relpath(p, root)}\t{os.path.relpath(z, root)}\t{h0}\t{s0}\t{s1}\n')
                tot0 += s0; tot1 += s1; nok += 1
            else:
                nbad += 1
        if i % 500 == 0:
            man.flush(); lf.flush()
            print(f'  {i}/{len(files)} {tot0 / 1e9:.2f} -> {tot1 / 1e9:.2f} GB', flush=True)
print(f'{step}: compressed {nok} files {tot0 / 1e9:.2f} -> {tot1 / 1e9:.2f} GB (saved {(tot0 - tot1) / 1e9:.2f}); failed {nbad}')
