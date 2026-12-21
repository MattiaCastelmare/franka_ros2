#!/usr/bin/env python3
"""Cleanup 2026-12-20: per-directory CLEANUP_20261220.md notes and summary statistics from the manifest.

Writes, for each top-level evidence directory touched (cbf_reactivity/<campaign>, container_preserve_20261201,
baseline/refactor dirs, the sim_runs root), a CLEANUP_20261220.md with counts and bytes per operation and reason, and
CLEANUP_20261220_files.tsv, the per-file list. Prints a JSON summary used by the report.
"""
import collections, json, os

EV = os.path.expanduser('~/franka_baseline_evidence')
SIM = os.path.expanduser('~/Git/franka_ros2/franka_simulation_experiments/sim_runs')
MAN = f'{EV}/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv'


def group(loc, path):
    if loc.startswith('container:'):
        return None
    if path.startswith(SIM):
        return SIM
    if path.startswith(EV + '/'):
        path = os.path.relpath(path, EV)
    q = path.split('/')
    if q[0] == 'cbf_reactivity':
        return f'{EV}/cbf_reactivity/{q[1]}'
    if q[0] == 'container_home_user_snapshot_20261126':
        return None                                   # directory no longer exists
    return f'{EV}/{q[0]}'


agg = collections.defaultdict(lambda: collections.Counter())
files = collections.defaultdict(list)
stats = collections.Counter()
for i, l in enumerate(open(MAN)):
    if i == 0:
        continue
    f = l.rstrip('\n').split('\t')
    if len(f) < 9:
        continue
    t, op, loc, path, repl, sha, nbytes, reason, status = f[:9]
    ok = status.startswith(('deleted_verified', 'compressed_verified', 'copied', 'archive'))
    stats[(op, loc.split(':')[0], 'ok' if ok else 'not_ok')] += 1
    key = reason.split(';')[0].split(' (')[0][:90]
    if op == 'COMPRESS':
        cb = int(reason.split('compressed_bytes=')[1].rstrip(')')) if 'compressed_bytes=' in reason else 0
        stats['compress_before'] += int(nbytes); stats['compress_after'] += cb
    g = group(loc, path)
    if g is None or not ok:
        continue
    agg[g][(op, key)] += 1
    agg[g][(op, key, 'bytes')] += int(nbytes)
    files[g].append(f'{op}\t{path}\t{repl}\t{sha}\t{nbytes}\t{reason}')
for g, c in agg.items():
    if not os.path.isdir(g):
        continue
    rows = sorted(k for k in c if len(k) == 2)
    with open(os.path.join(g, 'CLEANUP_20261220.md'), 'w') as f:
        f.write(f'# Cleanup of 2026-12-20 (checkpoint C-129): what changed in this directory\n\n'
                'Full per-file list: `CLEANUP_20261220_files.tsv` (operation, path, replacement or kept copy, original '
                'SHA-256, original bytes, reason). Global manifest: '
                '`~/franka_baseline_evidence/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv`.\n\n'
                '| operation | reason | files | original bytes |\n|---|---|---|---|\n')
        for k in rows:
            f.write(f'| {k[0]} | {k[1]} | {c[k]} | {c[k + ("bytes",)] / 1e6:,.1f} MB |\n')
        f.write('\n**Restore a compressed file:** `zstd -d --keep <file>.zst`. This recreates the original '
                'byte for byte; the SHA-256 is in the list. To restore a whole folder: '
                '`find <dir> -name "*.zst" -exec zstd -d --keep -q {} \\;`.\n\n'
                '**Deleted files** were byte-identical copies of a kept file (see the replacement column), or historical '
                'intermediate renders and redundant videos (video policy P1–P6 in '
                '`docs/framework_study/TPPC_CLEANUP_REPORT.md`).\n')
    with open(os.path.join(g, 'CLEANUP_20261220_files.tsv'), 'w') as f:
        f.write('operation\tpath\treplacement_or_kept_copy\toriginal_sha256\toriginal_bytes\treason\n')
        f.write('\n'.join(files[g]) + '\n')
print(json.dumps({' '.join(k) if isinstance(k, tuple) else k: v for k, v in stats.items()}, indent=1))
