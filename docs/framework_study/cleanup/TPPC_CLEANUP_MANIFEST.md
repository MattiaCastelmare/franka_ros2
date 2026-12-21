# TPPC_CLEANUP_MANIFEST: pointer

The machine-readable manifest of the 2026-12-20 cleanup (C-129).

- **Canonical:** `~/franka_baseline_evidence/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv` (SHA-256 in
  `TPPC_CLEANUP_MANIFEST.tsv.sha256` next to it).
- **Copy in the repo:** `TPPC_CLEANUP_MANIFEST.tsv.gz` (this folder), so the record survives if the evidence tree is
  lost.

**Columns (tab-separated):** `time  op  location  path  replacement_or_copy  sha256  bytes  reason  verification`.

| op | meaning |
|---|---|
| `COPY_RESIDUAL` | container-only file copied to `cleanup_20261219/container_residual/<campaign>/…` before the container copy was deleted |
| `DELETE` | file removed. `replacement_or_copy` is the kept byte-identical copy (`D1`, `D2/D3`, `D4`, `D5`) or the side-by-side or regenerable source (video policy P1–P6). `sha256` is the content hash, re-verified immediately before removal |
| `COMPRESS` | file replaced by `<name>.zst` (lossless; the decompressed SHA-256 equals `sha256`). `reason` contains `compressed_bytes=` and the restore command |
| `ARCHIVE_AND_DELETE` | the container's `~/.ros/log` (23 722 files) packed into `cleanup_20261219/archives/container_home_user_ros_log_20261220.tar.zst`, verified file by file, then removed |

- Rows with time `reconstructed` were rebuilt from `cbf_reactivity/COMPRESSED_FILES_T2a.tsv`. A concurrent rewrite of
  the manifest during T2a dropped them; each `.zst` was checked to be present.
- `verification` values: `deleted_verified` (100 044 rows), `compressed_verified` (8 258), `copied_sha256_verified`
  (1 502), `archive_restore_verified_23722_files` (1). There are no `SKIPPED` or `FAILED` rows: 109 805 operations,
  all verified.

**Per-directory views:** each touched evidence directory has `CLEANUP_20261220.md` and `CLEANUP_20261220_files.tsv`.
The scripts that produced the manifest are in `scripts/`.

**Second pass (C-130, 2026-12-20).** 7 725 `DELETE` rows were appended, with `C-130 S1`–`S9` in `reason`; the counts
above describe the first pass. The total is now 117 530 operations, all verified. For these rows
`replacement_or_copy` says how to regenerate the file, or where its data is. The first 109 806 lines are unchanged
(SHA-256 `eb358720…80d39`). Report: `../TPPC_CLEANUP_SECOND_PASS.md`.
