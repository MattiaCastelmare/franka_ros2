#!/usr/bin/env python3
"""Second, selective cleanup of ~/franka_baseline_evidence (2026-12-20, C-130).

  second_pass.py plan      write VIDEO_DECISIONS.tsv and PLAN.tsv (read only)
  second_pass.py rmdirs    remove directories left empty (not in protected or sealed trees)
  second_pass.py execute   re-hash and delete exactly the files in PLAN.tsv; append to the cleanup manifest

Protected prefixes are refused twice: when planning and again just before each deletion.
"""
import collections, datetime, hashlib, os, re, sys

EV = os.path.expanduser('~/franka_baseline_evidence')
W = f'{EV}/cleanup_20261219/second_pass_20261220'
MAN = f'{EV}/cleanup_20261219/TPPC_CLEANUP_MANIFEST.tsv'
U = 'cbf_reactivity/tppc_unified_20261218/'
PROT = ('cbf_reactivity/tppc_final_20261219/', 'real_robot/', 'cleanup_20261219/',
        # sealed framework-study evidence: not touched (empty directories only)
        'baseline_f708991/', 'refactor_', 'integration_humble_mattia_20261120/', 'cbf_monoliths_prep_20261120/')
REUSED = ('B01', 'B02', 'V301', 'V302r1')


def protected(p):
    if p.startswith(PROT):
        return True
    m = re.match(re.escape(U) + r'(cells|rec)/([A-Za-z0-9]+)', p)
    return bool(m and m.group(2) in REUSED)


# campaign -> {video relative to <campaign>/videos/: reason kept}
KEEP = {
 'tppc_unified_20261218': {
  'overview_S1_full.mp4': 'main v0-v5 comparison (7 panels), static ball; cited by both reports',
  'overview_M1_full.mp4': 'main v0-v5 comparison (7 panels), moving ball; v0/v3/v4 violation at 25-26 s',
  'overview_S1_clip.mp4': 'half-speed first pass of all versions (talk / paper supplement)',
  'overview_M1_clip.mp4': 'half-speed violation encounter of all versions (talk / paper supplement)',
  'pair_B_V0_S1_full.mp4': 'what circulation adds: HOCBF-only turns back, v0 passes the ball',
  'pair_V0_V3_S1_full.mp4': 'why v3 was selected: shallower pass and earlier rejoin than v0',
  'pair_V0_V3_M1_full.mp4': 'negative result: d_safe violation of v3 with the moving ball'},
 'link_speed_20261218': {
  'main_S1_full.mp4': 'Link Speed Cap on/off, static ball (decision D-8-6)',
  'main_M1_full.mp4': 'Link Speed Cap on/off, moving ball: the 2.9 mm violation',
  'main_M1_clip.mp4': 'half-speed view of the violation encounter'},
 'hard_ablation_20261216': {
  'main_S1_full.mp4': 'soft REF, least-unsafe hard (H45) and worst hard (H3), static ball',
  'main_M3_full.mp4': 'no hard/soft configuration is safe (dense fallback bars of H3)',
  'worstsafe_m2_M2_full.mp4': 'contact of the soft REF at 13.2 s against the only compliant hard set (H345)'},
 'minimal_arch_20261218': {
  'progressive_S1_full.mp4': 'all five architectures E0-E4: E1 excursion, E2 violation, E4 contact',
  'progressive_M1_full.mp4': 'all five architectures E0-E4: E3 and E4 violations',
  'main_S1_full.mp4': 'large view of the E4 contact: why the minimal set was rejected (D-8-5)'},
 'tppc_on_off_20261218': {
  'main_S1_full.mp4': 'TPPC v0 contribution with the Link Speed Cap on: turn-back vs base-side pass',
  'main_M1_full.mp4': 'HOCBF-only violation (59 mm) during a perception dropout'},
 'r10_hocbf_terms_20261215': {
  'ABC_comparison_seed0.mp4': 'effect of the second-order HOCBF terms; basis of the adopted geometric term',
  'ABC_comparison_seed1.mp4': 'two-way branch at the second encounter (R10 section 6.2); seed 2 repeats it',
  'B_vs_BNOCAP_annotated_full.mp4': 'Retreat Cap on/off: basis of D-8-3',
  'REF_vs_REFNOGOV_annotated_full.mp4': 'State Governor on/off under TPPC: basis of D-8-4',
  'REF_vs_REFNOSPEED_annotated_full.mp4': 'safety violation (87 mm) without the speed cap, perception error (F-8-193)'},
 'r5_e123_20261202': {
  'r6_iter4_moving_C_v0_v1_v2_sync_1x.mp4': 'go-around, v0, v1 and v2 in one video; v2 violation (64 mm)'},
 'wei_circulation_20261201': {
  'onpath_5arms_sync_1x.mp4': 'literature baseline (Wei et al. VII-B): the static stall is not removed',
  'combined_5arms_sync_1x.mp4': 'literature baseline: the only scenario where soft circulation helps a little'},
 'r7_reference_20261214': {
  '0_statico_PRIMA_della_memoria_non_sicuro.mp4': 'abandoned R7: 25 mm near-contact while the ball is unseen (F-8-168)',
  '2_dinamico_confronto.mp4': 'abandoned R7: d_safe violation (94 mm) and no gain with the moving ball (F-8-169)'},
 'r9_deformed_path_20261214': {
  'finali/1_statico.mp4': 'abandoned R9: the jumpy behaviour the user rejected by video (static)',
  'finali/3_misto.mp4': 'abandoned R9: same, static plus moving obstacle',
  'tppc_v0_v1_v2/3_misto.mp4': 'only v0-v2 comparison in the combined scenario; v1 violation (89 mm)'},
 'viz_opt_ab_20261201': {
  'static_moving_A_vs_B_sync_1x.mp4': 'the stall at the static ball in both QP formulations: motivates circulation (F-8-143)'},
 'zone_fade_ab_20261124': {
  'S4e_side_by_side.mp4': 'the only scenario where the zone fade acts; contact in both arms'},
 'state_governor_shp2_20261124': {
  'T3_side_by_side_AB.mp4': 'clearest State Governor effect: self-collision margin lost without it',
  'S4e_side_by_side_AB.mp4': 'position trips with an overpowered barrier; plant-side cause still unverified (F-8-74)'},
 'governor_abc_20261123': {
  'S1_side_by_side.mp4': 'phase governor: lost throughput beside the path',
  'S2_side_by_side.mp4': 'phase governor: presses on the barrier at the on-path ball'},
}
LIVE = 'No Gazebo state log (live screen capture): not re-renderable frame by frame; the motion is in the kept rosbag/truth data'
LOG = 'regenerable from the kept Gazebo state logs (*_sync.json, campaign render and compose scripts)'
# campaign -> [(regex on path relative to videos/, reason, regeneration)]; first match wins; every video must match
DROP = {
 'tppc_unified_20261218': [(r'pair_V0_V[45]_|pair_V3_V4_', 'v4 and v5 behave almost like v3; both are in the overview videos', LOG),
                           (r'pair_.*_clip', 'half-speed cut of a kept or overview video', LOG),
                           (r'pair_B_V0_M1_full', 'both arms are in overview_M1_full', LOG)],
 'link_speed_20261218': [(r'unpatched/', 'same video before the tooltip patch; patch documented in REPORT.md', LOG),
                         (r'main_S1_clip', 'cut of main_S1_full; no safety event', LOG)],
 'hard_ablation_20261216': [(r'_clip', 'half-speed cut of a full video', LOG),
                            (r'main_M2_full', 'the REF contact is in worstsafe_m2_M2_full; the H3 manoeuvre is in the kept strip validation/val_circ_E019_H3_M2_zoom.png', LOG),
                            (r'main_M1_full|worstsafe_S1_full', 'no behaviour beyond the kept comparisons; numbers in REPORT.md', LOG)],
 'minimal_arch_20261218': [(r'_clip', 'half-speed cut of a full video', LOG),
                           (r'e0_vs_e1|main_M1_full', 'every panel is contained in the progressive video', LOG)],
 'tppc_on_off_20261218': [(r'_clip', 'half-speed cut of the kept full video', LOG)],
 'r10_hocbf_terms_20261215': [(r'ABC_comparison_seed2', 'repeats the seed-1 branch', LOG),
                              (r'_encounters', 'slow-motion cut of an annotated full video', LOG),
                              (r'BPIECE', 'PIECE not adopted; n = 1; numbers in R10 section 7', LOG),
                              (r'REFC113', 'same cells (N01, G01) as REF_vs_REFNOGOV', LOG),
                              (r'REF_(static|moving)_annotated_full', 'REF is panel E0/A0 of the kept minimal-architecture and hard-ablation videos', LOG)],
 'r5_e123_20261202': [(r'iter1', 'camera drift (render artefact); go-around stall documented in R6', LOG),
                      (r'iter[23]', 'every panel is in iter4', LOG)],
 'wei_circulation_20261201': [(r'moving|multi', 'effects reported in the R4 results table; no contact', LOG)],
 'r7_reference_20261214': [(r'1_statico|3_misto', 'abandoned approach; safe runs, numbers in R7 section 3.1', LOG)],
 'r8_memory_20261214': [(r'.', 'abandoned; the new rows never acted in these runs, verdict and numbers in R8', LOG)],
 'r9_deformed_path_20261214': [(r'^[123]_', 'superseded one-shift version of R9', LOG),
                               (r'finali/2_', 'same verdict as the two kept R9 videos', LOG),
                               (r'tppc_v0_v1_v2/[12]_', 'v0-v2 rerun under the frozen architecture in the unified campaign', LOG)],
 'tppc_v0_3scen_20261214': [(r'.', 'the same v0 runs are the left panel of the kept R7 (static, moving) and v0-v1-v2 (combined) videos', LOG)],
 'viz_p24piece_20261201': [(r'.', 'every B run is INVALID (QP 67-80 Hz); superseded by the valid viz_opt_ab video', LIVE)],
 'zone_fade_ab_20261124': [(r'.', 'the fade never activates: both arms ran identical code', LIVE)],
 'state_governor_shp2_20261124': [(r'.', 'arms visually identical or similar (README section 7); tables decide', LIVE)],
 'state_governor_onoff_viz_20261125': [(r'.', 'single seed, no safety difference; governor inert or near-identical in two of three; results table in README; State Governor covered by SHP-2 T3/S4e and R10', LIVE)],
 'governor_abc_20261123': [(r'S3', 'the three arms are statistically indistinguishable', LIVE)],
 'cmd3_governor_20261123': [(r'.', 'phase-governor pilot: every cell fails the rate gate; superseded by governor_abc', LIVE)],
}
AUTO = {'joint_positions.png', 'motion_effort_norms.png', 'joint_velocities.png', 'joint_effort_torques.png',
        'joint_commanded_torques.png', 'min_distance.png', 'cbf_min_h.png', 'cbf_h_by_link.png', 'joint_accelerations.png',
        'comm_health.png', 'qdot_nom_vs_safe_norms.png'}
REPLOT = 'regenerable: cleanup/scripts/replot_experiment_log.py on the kept '


def plan():
    sha = {}
    for line in open(f'{W}/S0_before.sha'):
        h, p = line.rstrip('\n').split('  ', 1)
        sha[p[2:]] = h
    byhash = collections.defaultdict(list)
    for p, h in sha.items():
        byhash[h].append(p)
    out, vid = {}, []

    def add(p, rule, reason, repl):
        assert not protected(p), p
        out.setdefault(p, (rule, reason, repl))
    for p in sorted(sha):
        if p.endswith(('.mp4', '.mkv', '.mov')) and not protected(p):
            m = re.match(r'cbf_reactivity/([^/]+)/videos/(.+)$', p)
            c, r = m.groups()
            if r in KEEP.get(c, {}):
                vid.append((c, r, 'KEEP', KEEP[c][r], ''))
                continue
            why = next(((a, b) for rx, a, b in DROP[c] if re.search(rx, r)), None)
            assert why, p
            vid.append((c, r, 'DELETE', *why))
            add(p, 'S1 video', *why)
    nkeep = sum(v[2] == 'KEEP' for v in vid)
    assert nkeep == sum(map(len, KEEP.values())), 'a kept video is missing'
    H = ('cbf_reactivity/', 'container_preserve_20261201/')
    for p in sorted(sha):
        if protected(p) or not p.startswith(H) or p in out:
            continue
        d, b = os.path.split(p)
        if b in AUTO:
            csv = next((f for f in (f'{d}/experiment_log.csv', f'{d}/experiment_log.csv.zst')
                        if f in sha and os.path.getsize(f'{EV}/{f}') > 5000), None)
            if csv:
                add(p, 'S2 per-cell logger plot', 'automatic plot of the cell CSV, cited nowhere', REPLOT + os.path.basename(csv))
        elif re.search(r'container_preserve_20261201/home_user/(abc_20261123/plots|sg_20261124/plots|sgrc_20261125/out)/.+\.png$', p):
            k = [q for q in byhash[sha[p]] if q.startswith('cbf_reactivity/')]
            if k:
                add(p, 'S3 duplicate plot', 'byte-identical copy of the plot in the campaign directory', k[0])
        elif re.search(r'r10_hocbf_terms_20261215/analysis/(cap|gov|spd)?strips/.+\.png$|r10_hocbf_terms_20261215/analysis/refviz/st_[^/]+/.+\.png$', p):
            add(p, 'S4 video overlay strip', 'plot overlay composed into the annotated R10 videos',
                'regenerable from analysis/**/*_series.npz with scripts/{cap,gov,spd,piece,ref}_plots.py')
        elif '/state_governor_onoff_viz_20261125/frames/' in p:
            add(p, 'S5 screenshots', 'contact sheets and zooms, cited nowhere', 'results table in README.md')
        elif re.search(r'/stage1/official_work/eg1_results(_ablation)?/\d+/plot_.+\.pdf$', p):
            add(p, 'S6 third-party plots', 'plots of the official Wei et al. example; conclusions in R4 (F-8-148)',
                'data kept: all_info.pkl.zst, summary.pkl.zst; stage1_official_analysis.json, example1.png')
        elif re.search(r'/videos/(.+/)?[^/]+_txt/[^/]+\.txt$', p):
            add(p, 'S7 rendering intermediate', 'ffmpeg drawtext input (title, labels, summaries)', 'rewritten by the campaign make_videos.py')
        elif re.search(r'/governor_abc_20261123/videos/(v2_midcam|v3_unequal_windows)/([^/]+|metrics/[^/]+\.err)$', p):
            add(p, 'S8 debug output', 'sidecars of framing tests whose videos were removed in C-129', 'README section 8 describes the tests')
        elif p.endswith('.pyc'):
            src = re.sub(r'__pycache__/([^/]+)\.cpython-\d+(\.opt-\d|\.pytest[^/]*|-pytest[^/]*)?\.pyc$', r'\1.py', p)
            if not os.path.exists(f'{EV}/{src}'):   # head_check sources: the copy kept by C-129 step D5
                src = src.replace('container_preserve_20261201/home_user/head_check_abc/',
                                  'cbf_reactivity/governor_abc_20261123/head_check/')
            if os.path.exists(f'{EV}/{src}'):
                add(p, 'S9 temporary file', 'Python bytecode cache', src)
            else:
                print('pyc without source, kept:', p)
        elif p.endswith('.pid'):
            add(p, 'S9 temporary file', 'process id of a finished run', '')
    with open(f'{W}/VIDEO_DECISIONS.tsv', 'w') as f:
        f.write('campaign\tvideo\tdecision\treason\tregeneration\tbytes\n')
        for c, r, *x in vid:
            f.write('\t'.join([c, r, *x, str(os.path.getsize(f'{EV}/cbf_reactivity/{c}/videos/{r}'))]) + '\n')
    n, b = collections.Counter(), collections.Counter()
    with open(f'{W}/PLAN.tsv', 'w') as f:
        for p, (rule, reason, repl) in sorted(out.items()):
            s = os.path.getsize(f'{EV}/{p}')
            n[rule] += 1
            b[rule] += s
            f.write(f'{p}\t{sha[p]}\t{s}\t{rule}\t{reason}\t{repl}\n')
    for k in sorted(n):
        print(f'{k:32s}{n[k]:6d}{b[k] / 1e6:10.1f} MB')
    print('total', sum(n.values()), round(sum(b.values()) / 1e6, 1), 'MB; videos kept', nkeep, 'deleted', n['S1 video'])


def execute():
    rows = [l.rstrip('\n').split('\t') for l in open(f'{W}/PLAN.tsv')]
    done = 0
    with open(MAN, 'a') as man, open(f'{W}/execute.log', 'a') as log:
        for p, h, s, rule, reason, repl in rows:
            full = f'{EV}/{p}'
            assert not protected(p) and os.path.realpath(full) == full, p
            if not os.path.exists(full):
                log.write(f'ABSENT {p}\n')
                continue
            if hashlib.sha256(open(full, 'rb').read()).hexdigest() != h:
                log.write(f'SKIPPED_HASH_CHANGED {p}\n')
                continue
            os.remove(full)
            now = datetime.datetime.now().isoformat(timespec='seconds')
            man.write(f'{now}\tDELETE\thost\t{p}\t{repl}\t{h}\t{s}\tC-130 {rule}: {reason}\tdeleted_verified\n')
            done += 1
    print('deleted', done, 'of', len(rows), 'files')


def rmdirs():
    """Remove directories emptied by these deletions, or empty before, outside the protected and sealed trees."""
    cand = {os.path.dirname(l.split('\t')[0]) for l in open(f'{W}/PLAN.tsv')}
    cand |= {d.rstrip('\n')[2:] for d in open(f'{W}/EMPTY_DIRS.txt')}
    nd = 0
    with open(f'{W}/execute.log', 'a') as log:
        while cand:
            up = set()
            for d in sorted(cand, key=len, reverse=True):
                f = f'{EV}/{d}'
                if d.count('/') < 2 or protected(d + '/') or not os.path.isdir(f) or os.listdir(f):
                    continue
                os.rmdir(f)
                log.write(f'RMDIR {d}\n')
                nd += 1
                up.add(os.path.dirname(d))
            cand = up
    print('removed', nd, 'empty directories')


{'plan': plan, 'execute': execute, 'rmdirs': rmdirs}[sys.argv[1]]()
