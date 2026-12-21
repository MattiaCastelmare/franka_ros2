#!/usr/bin/env python3
"""Hard-constraint ablation campaign: all metrics of one cell (IN THE CONTAINER, read-only). Definitions:
CAMPAIGN_PLAN.md §5 (fixed before results). Ground truth is used for EVALUATION only.
TPPC final campaign (2026-12-19): box-aware. For an obstacle with half extents (truth.npz obstacle_half_extents,
written by ground_truth_node for shape: box) every "obstacle surface" distance below is the exact point-to-box
distance; for a sphere it is |p - c| - r exactly as before (so sphere cells give identical numbers). The legacy
class column (`cls`, with 'retreat') is kept for continuity only; the campaign's classes are passage.py's.
usage: hc_metrics.py <cell_dir> [--series <out.npz>] -> one JSON line (last line of stdout)
"""
import json, os, re, sys
import numpy as np
import pinocchio as pin
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from ament_index_python.packages import get_package_share_directory
from franka_experiments.utils.config import load_config_file
from franka_experiments.utils.kinematics import CBFKinematics, build_urdf_with_sc
from franka_experiments.utils.cbf_state_rows import build_self_collision_builder, FR3_JOINTS
from franka_experiments.utils.self_collision import segment_segment_closest
from franka_experiments.utils.cbf_diagnostics import STATUS_FIELDS
from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER
from franka_experiments.utils.config import load_franka_joint_limits

D_SAFE = 0.10
C = np.array([0.4, 0.0, 0.45]); R = 0.25; CYCLE = 6.0
DT = 0.01
F = {n: i for i, n in enumerate(STATUS_FIELDS)}
NUM = r'([-+]?(?:[\d.]+(?:e[-+]?\d+)?|inf|nan))'

rd = sys.argv[1].rstrip('/')
series_out = sys.argv[sys.argv.index('--series') + 1] if '--series' in sys.argv else None
ep = json.load(open(rd + '/run_manifest_sim.json'))['episode']
cres = json.load(open(rd + '/cell_result.json'))
cl = cres.get('closed_loop') or {}
t_start, t_end = ep['t_start_sim'], ep['t_end_sim']
g = np.arange(t_start + 0.2, t_end - 0.05, DT)            # 100 Hz evaluation grid (sim time)
tg = g - t_start                                           # episode time

# ── truth ────────────────────────────────────────────────────────────────────
z = np.load(rd + '/truth.npz', allow_pickle=True)
tt = z['t']; lab = list(z['labels']); r_cp = z['cp_radius']
ii = np.clip(np.searchsorted(tt, g), 0, len(tt) - 1)
H = z['cp'][ii][:, lab.index('fr3_link8#2')]
r_hand = float(r_cp[lab.index('fr3_link8#2')])
gap_all = z['gap'][ii]                                     # (N, ncp, nobs) or (N, ncp, 1)
nobs = z['p'].shape[1]
gap_obs = gap_all.reshape(len(g), len(lab), -1)            # per obstacle
gmin = gap_obs.reshape(len(g), -1).min(1)
r_ball = z['obstacle_radius']
HE = (z['obstacle_half_extents'] if 'obstacle_half_extents' in z.files else np.zeros((len(r_ball), 3)))
HE = np.asarray(HE, float).reshape(len(r_ball), 3)


def surf(Pts, Cb, b):
    """Distance from points (..., 3) to obstacle b's surface, centre(s) Cb broadcastable to Pts (signed)."""
    if np.any(HE[b] > 0):
        q = np.abs(Pts - Cb) - HE[b]
        return np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(q.max(axis=-1), 0.0) - float(r_ball[b])
    return np.linalg.norm(Pts - Cb, axis=-1) - float(r_ball[b])


PHI72 = np.radians(np.arange(0.0, 360.0, 5.0))


def surf_to_circle(Pb, b):
    """Obstacle surface to the task circle, per time sample (sphere: the closed form of the earlier campaigns)."""
    if np.any(HE[b] > 0):
        pts = np.stack([np.full_like(PHI72, C[0]), C[1] + R * np.cos(PHI72), C[2] + R * np.sin(PHI72)], -1)
        return surf(pts[None, :, :], Pb[:, None, :], b).min(1)
    return np.hypot(Pb[:, 0] - C[0], np.hypot(Pb[:, 1] - C[1], Pb[:, 2] - C[2]) - R) - float(r_ball[b])
# full-rate truth for the safety integrals (finer than 100 Hz)
w = (tt >= g[0]) & (tt <= g[-1]); tw = tt[w]; dtw = np.diff(tw, append=tw[-1])
gw = z['gap'][w].reshape(w.sum(), -1).min(1)
qw = z['q'][w]

# ── bag ──────────────────────────────────────────────────────────────────────
def bag(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=rd + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = {k: [] for k in topics}
    while r.has_next():
        name, d, t = r.read_next()
        out[name].append((t * 1e-9, deserialize_message(d, topics[name])))
    return out

B = bag({'/NS_1/cbf_status': Float64MultiArray, '/NS_1/ee_desired': PointStamped, '/NS_1/ee_actual': PointStamped,
         '/NS_1/qddot_safe': Float64MultiArray, '/NS_1/franka/joint_states': JointState,
         '/NS_1/qddot_nom': Float64MultiArray})
S = np.array([[tb] + list(m.data[:len(STATUS_FIELDS)]) for tb, m in B['/NS_1/cbf_status']
              if t_start <= tb <= t_end and len(m.data) >= len(STATUS_FIELDS)])
col = lambda n: S[:, 1 + F[n]]
pd_t = np.array([tb for tb, _ in B['/NS_1/ee_desired']]); PD = np.array([[m.point.x, m.point.y, m.point.z] for _, m in B['/NS_1/ee_desired']])
pa_t = np.array([tb for tb, _ in B['/NS_1/ee_actual']]); PA = np.array([[m.point.x, m.point.y, m.point.z] for _, m in B['/NS_1/ee_actual']])

def interp3(ts, X, tq):
    return np.stack([np.interp(tq, ts, X[:, k]) for k in range(X.shape[1])], 1)

PDg = interp3(pd_t, PD, g); PAg = interp3(pa_t, PA, g)

# ── criterion 1: tracking ────────────────────────────────────────────────────
def phase(P):
    return np.unwrap(np.arctan2(P[:, 2] - C[2], P[:, 1] - C[1]))

ryz = np.hypot(H[:, 1] - C[1], H[:, 2] - C[2])
off = np.hypot(H[:, 0] - C[0], ryz - R)
on = off < 0.05
th = phase(H); thd = phase(PDg)
dirn = np.sign(thd[-1] - thd[0]) or 1.0
dth = np.diff(th, prepend=th[0]) * dirn                    # forward phase increments of the hand
ref_adv = abs(thd[-1] - thd[0])
fwd_on = float(np.clip(dth[on], 0, None).sum())
track = np.linalg.norm(PAg - PDg, axis=1)
ang = np.degrees(np.mod(np.arctan2(H[:, 2] - C[2], H[:, 1] - C[1]), 2 * np.pi))
cov = len(np.unique((ang[on] // 10).astype(int))) / 36.0
spd = np.zeros(len(g)); k = 5
spd[k:-k] = np.linalg.norm(H[2 * k:] - H[:-2 * k], axis=1) / (2 * k * DT)
VH = np.gradient(H, DT, axis=0)

# ── encounters (plan §5, criterion 3) ────────────────────────────────────────
def circle_pts(phi):
    return np.stack([np.full_like(phi, C[0]), C[1] + R * np.cos(phi), C[2] + R * np.sin(phi)], -1)

encs = []
for b in range(nobs):
    Pb = z['p'][ii][:, b]; rb = float(r_ball[b]); clear_s = r_hand + D_SAFE      # clearance from the SURFACE
    gb = gap_obs[:, :, b].min(1)
    bc = surf_to_circle(Pb, b)                                                    # obstacle surface to circle
    threat = (gb < 0.25) | ((bc < 0.25) & (np.linalg.norm(H - Pb, axis=1) < 0.40))
    idx = np.flatnonzero(threat)
    if not len(idx):
        continue
    segs = []; s0 = idx[0]; p = idx[0]
    for i in idx[1:]:
        if (i - p) * DT > 1.0:
            segs.append((s0, p)); s0 = i
        p = i
    segs.append((s0, p))
    segs = [s for s in segs if (s[1] - s[0]) * DT >= 0.3]
    hand_phi = np.arctan2(H[:, 2] - C[2], H[:, 1] - C[1])
    for a, e in segs:
        sl = slice(a, e + 1)
        # obstructing: ball centre within `clear` of the circle arc within +-45 deg of the hand's phase
        obstr = False
        for i in range(a, e + 1, 5):
            arc = circle_pts(hand_phi[i] + np.radians(np.linspace(-45, 45, 19)))
            if np.min(surf(arc, Pb[i], b)) < clear_s:
                obstr = True; break
        dur = (e - a) * DT
        valid = np.hypot(H[sl, 1] - C[1], H[sl, 2] - C[2]) >= R - 0.10
        prog = float(np.clip(dth[sl][valid], 0, None).sum()) / (2 * np.pi * max(dur, DT) / CYCLE)
        cum = np.cumsum(dth[sl]); reversal = float(np.degrees(max(0.0, np.max(np.maximum.accumulate(cum) - cum))))
        depth = float(np.max(C[0] - H[sl, 0]))
        stopped = float((spd[sl] < 0.03).sum() * DT)
        nvec = H[sl] - Pb[sl]; nn = np.linalg.norm(nvec, axis=1, keepdims=True); nh = nvec / np.maximum(nn, 1e-9)
        vn = np.sum(VH[sl] * nh, 1); vt = np.linalg.norm(VH[sl] - vn[:, None] * nh, axis=1)
        near = gb[sl] < 0.25
        tan_share = float(vt[near].sum() / max(vt[near].sum() + np.abs(vn[near]).sum(), 1e-9)) if near.any() else float('nan')
        swept = float(np.degrees(np.sum(np.arccos(np.clip(np.sum(nh[1:] * nh[:-1], 1), -1, 1)))))
        # skipped sectors: crossed forward during [a, e+3 s] while off-path, inside the circle, sector point unblocked
        e2 = min(len(g) - 1, e + int(3.0 / DT)); skipped = set()
        sec = np.floor(np.degrees(th[a:e2 + 1] * dirn) / 10.0).astype(int)
        for j in np.flatnonzero(np.diff(sec) > 0):
            i = a + j + 1
            ctr = np.radians((sec[j + 1] * 10.0) * dirn)
            pt = circle_pts(np.array([ctr]))[0]
            inside = (np.hypot(H[i, 1] - C[1], H[i, 2] - C[2]) < R - 0.05) and abs(H[i, 0] - C[0]) < 0.10   # plan §9 #1
            if off[i] >= 0.05 and inside and float(surf(pt, Pb[i], b)) >= clear_s:
                skipped.add(int(sec[j + 1]))
        after = np.flatnonzero(off[e:] < 0.05)
        rejoin = float(after[0] * DT) if len(after) else float(tg[-1] - tg[e])
        rejoined = bool(len(after))
        mg = float(gb[sl].min())
        flags = dict(unsafe=mg < D_SAFE, stop=stopped >= 1.0 and prog < 0.3,
                     retreat=depth > 0.15 or reversal > 20.0, shortcut=len(skipped) * 10 >= 30)
        if flags['unsafe']:
            cls = 'unsafe'
        elif flags['stop']:
            cls = 'stop'
        elif flags['retreat']:
            cls = 'retreat'
        elif flags['shortcut']:
            cls = 'shortcut'
        elif prog >= 0.5 and (tan_share >= 0.5 or np.isnan(tan_share)) and rejoined and rejoin <= 3.0:
            cls = 'circumvention'
        elif not rejoined and tg[e] > tg[-1] - 3.0:
            cls = 'censored'                               # recovery window cut by the episode end (plan §9 #2)
        else:
            cls = 'partial'
        encs.append(dict(obstacle=b, t0=round(float(tg[a]), 2), t1=round(float(tg[e]), 2), dur=round(dur, 2),
                         obstructing=obstr, min_gap=round(mg, 4), enc_prog=round(prog, 3), stopped_s=round(stopped, 2),
                         reversal_deg=round(reversal, 1), max_depth=round(depth, 3), tan_share=round(tan_share, 3),
                         swept_deg=round(swept, 1), skipped_deg=10 * len(skipped), rejoin_s=round(rejoin, 2),
                         rejoined=rejoined, max_off=round(float(off[sl].max()), 3), cls=cls, **flags))

# unnecessary retreat (R6): depth > 5 cm outside threat and 3 s recovery windows
threat_any = np.zeros(len(g), bool)
for b in range(nobs):
    Pb = z['p'][ii][:, b]; gb = gap_obs[:, :, b].min(1)
    bc = surf_to_circle(Pb, b)
    threat_any |= (gb < 0.25) | ((bc < 0.25) & (np.linalg.norm(H - Pb, axis=1) < 0.40))
recov = np.zeros(len(g), bool); last = -1e9
for i in range(len(g)):
    if threat_any[i]:
        last = tg[i]
    elif tg[i] - last <= 3.0:
        recov[i] = True
other = ~threat_any & ~recov
depth_all = C[0] - H[:, 0]
unnec = other & (depth_all > 0.05)

ob = [e for e in encs if e['obstructing'] and e['cls'] != 'censored']
n_ob = len(ob)
cnt = {c: sum(e['cls'] == c for e in ob) for c in ('circumvention', 'stop', 'retreat', 'shortcut', 'partial', 'unsafe')}
cnt['censored'] = sum(e['obstructing'] and e['cls'] == 'censored' for e in encs)
frac = lambda key: (sum(bool(e[key]) for e in ob) / n_ob) if n_ob else float('nan')
nanmean = lambda xs: float(np.mean(xs)) if len(xs) else float('nan')
rej = [e['rejoin_s'] for e in encs if e['obstructing']]

# ── criterion 2: safety ──────────────────────────────────────────────────────
viol = np.clip(D_SAFE - gw, 0, None)
contacts = int(np.sum(np.diff((gw <= 0).astype(int)) == 1) + (1 if len(gw) and gw[0] <= 0 else 0))
dmin_p = col('d_obstacle_min')
perc_t = S[:, 0]
truth_at_p = np.interp(perc_t, tw, gw)
near = truth_at_p < 0.30
perr = dmin_p[near] - truth_at_p[near]
perr = perr[np.isfinite(perr)]

# self-collision gap from the true joint angles on the controller's capsule model (R10 r10_sc.py method)
ctl = load_config_file(os.path.join(get_package_share_directory('franka_experiments'), 'config', 'fr3_control.yaml'))['params']
excl = [str(s) for s in (ctl.get('self_collision_exclude_pairs') or [])]
urdf = build_urdf_with_sc(hand=True, safety_distance=0.0)
sk = CBFKinematics(pin.buildModelFromUrdf(urdf))
qi = [sk.model.joints[sk.model.getJointId(j)].idx_q for j in FR3_JOINTS]
vi = [sk.model.joints[sk.model.getJointId(j)].idx_v for j in FR3_JOINTS]
scb = build_self_collision_builder(urdf, sk.resolve_frame_id, arm_v_ids=vi, exclude_pairs=excl, margin=0.02)

def sc_gap(q7):
    qf = pin.neutral(sk.model); qf[qi] = q7
    sk.update(qf, np.zeros(sk.model.nv), with_jdot=False)
    scb._world_endpoints(sk)
    best = np.inf
    for (i, j) in scb._pairs:
        _, _, d = segment_segment_closest(scb._w1[i], scb._w2[i], scb._w1[j], scb._w2[j])
        best = min(best, d - scb._radius[i] - scb._radius[j])
    return best

isc = np.flatnonzero(w)[::20]                              # ~50 Hz of the ~1 kHz truth grid
sc = np.array([sc_gap(z['q'][k]) for k in isc]); t_sc = tt[isc]
dt_sc = np.diff(t_sc, append=t_sc[-1])

# joint limits as the controller uses them
jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])   # = cbf_state_rows.FR3_JOINT_KEYS
qmin = np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER); qmax = np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)
qmarg = np.minimum(qw - qmin, qmax - qw)

# sigma_min and TPPC activity from CBFDIAG
sig = []; tp = []
for ln in open(rd + '/launch.log', errors='replace'):
    if 'CBFDIAG t=' not in ln:
        continue
    m = re.search(r'CBFDIAG t=' + NUM, ln)
    if not m or not (t_start <= float(m.group(1)) <= t_end):
        continue
    ms = re.search(r' sigma=' + NUM, ln)
    if ms:
        sig.append((float(m.group(1)), float(ms.group(1))))
    mt = re.search(r' tppc=' + NUM + '/' + NUM + '/' + NUM, ln)
    if mt:
        tp.append((float(m.group(1)), float(mt.group(1)), float(mt.group(3))))
sig = np.array(sig) if sig else np.zeros((0, 2)); tp = np.array(tp) if tp else np.zeros((0, 3))

# ── diagnostics: QP ──────────────────────────────────────────────────────────
lvl = col('fallback_level')
full = lvl == 0
fb = ~full
fb_eps = []
i = 0
while i < len(fb):
    if fb[i]:
        j = i
        while j + 1 < len(fb) and fb[j + 1]:
            j += 1
        fb_eps.append((j - i + 1) * DT); i = j + 1
    else:
        i += 1
fault = col('fault_braking') > 0
dg = None
if os.path.exists(rd + '/campaign_diag.csv'):
    import csv
    rows = list(csv.DictReader(open(rd + '/campaign_diag.csv')))
    dg = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} if rows else None
    if dg is not None:
        keep = (dg['t'] >= t_start) & (dg['t'] <= t_end)
        dg = {k: v[keep] for k, v in dg.items()}
fams = ('obs', 'sc', 'qlim', 'sing', 'spd')
diag = {}
if dg is not None and len(dg['t']):
    st = dg['status']; n = len(st)
    math_inf = np.isin(st, (-100, -3, 3)); num_fail = np.isin(st, (-2, -4, -6, -7, -200, -10))
    fullt = dg['level'] == 0
    diag = dict(ticks=n, status_counts={str(int(s)): int((st == s).sum()) for s in np.unique(st)},
                math_infeasible_frac=round(float(math_inf.mean()), 4), numerical_fail_frac=round(float(num_fail.mean()), 4),
                box_empty_frac=round(float((st == -100).mean()), 4),
                state_box_empty_ticks=int((dg['state_empty'] > 0).sum()), slew_empty_ticks=int((dg['slew_empty'] > 0).sum()),
                ref_box_repair_ticks=int((dg['ref_box_conflict'] > 0).sum()),
                ref_slew_yield_ticks=int((dg['ref_slew_conflict'] > 0).sum()),
                inaccurate_frac=round(float((st == 2).mean()), 4),
                iters_p50=float(np.percentile(dg['iters'], 50)), iters_p99=float(np.percentile(dg['iters'], 99)),
                rows_mean=round(float(dg['n_c'].mean()), 1), rows_max_diag=int(dg['n_c'].max()),
                **{f'resid_max_{f}': round(float(np.nanmax(dg[f'viol_{f}'][fullt])) if fullt.any() else float('nan'), 5) for f in fams},
                **{f'resid_p99_{f}': round(float(np.nanpercentile(dg[f'viol_{f}'][fullt], 99)) if fullt.any() else float('nan'), 5) for f in fams},
                **{f'rows_mean_{f}': round(float(dg[f'n_{f}'].mean()), 2) for f in fams},
                **{f'slack_max_{f}': round(float(np.nanmax(dg[f'slack_{f}'])), 4) for f in fams},
                **{f'slack_active_frac_{f}': round(float(np.nanmean(dg[f'slack_{f}'] > 1e-3)), 4) for f in fams},
                box_bind_frac=round(float(np.mean((dg['box_lb_bind'] + dg['box_ub_bind']) > 0)), 4),
                # the EMITTED fallback command against the (hard) rows of the same tick (plan §9 change 3)
                **{f'fb_viol_frac_{f}': round(float(np.nanmean(dg[f'viol_{f}'][~fullt] > 1e-3)) if (~fullt).any() else 0.0, 4) for f in fams},
                **{f'fb_viol_max_{f}': round(float(np.nanmax(dg[f'viol_{f}'][~fullt])) if (~fullt).any() else 0.0, 4) for f in fams})

# requested vs executed acceleration, jerk
qs = np.array([[tb] + list(m.data[:7]) for tb, m in B['/NS_1/qddot_safe'] if t_start <= tb <= t_end])
js = B['/NS_1/franka/joint_states']
names = [f'fr3_joint{i}' for i in range(1, 8)]
JT = []; JV = []
for tb, m in js:
    if t_start - 0.1 <= tb <= t_end + 0.1 and len(m.velocity) >= 7:
        idx = [list(m.name).index(n) for n in names]
        JT.append(tb); JV.append([m.velocity[k] for k in idx])
JT = np.array(JT); JV = np.array(JV)
exe = {}
if len(qs) > 10 and len(JT) > 10:
    tq = qs[:, 0]; tq = tq[(tq + DT <= JT[-1]) & (tq >= JT[0])]
    qs2 = qs[np.isin(qs[:, 0], tq)][:, 1:]
    v0 = np.stack([np.interp(tq, JT, JV[:, k]) for k in range(7)], 1)
    v1 = np.stack([np.interp(tq + DT, JT, JV[:, k]) for k in range(7)], 1)
    a_exec = (v1 - v0) / DT
    dif = np.linalg.norm(a_exec - qs2, axis=1)
    jerk = np.linalg.norm(np.diff(qs[:, 1:], axis=0), axis=1) / np.maximum(np.diff(qs[:, 0]), 1e-4)
    exe = dict(acc_req_rms=round(float(np.sqrt(np.mean(np.sum(qs2 ** 2, 1)))), 3),
               acc_req_max=round(float(np.abs(qs2).max()), 3),
               acc_exec_err_rms=round(float(np.sqrt(np.mean(dif ** 2))), 3),
               acc_exec_err_p99=round(float(np.percentile(dif, 99)), 3),
               jerk_p50=round(float(np.percentile(jerk, 50)), 1), jerk_p99=round(float(np.percentile(jerk, 99)), 1),
               qdot_max_ratio=None)
    # Minimal-architecture campaign (2026-12-18): the per-tick slew step of the EMITTED command, normalised to one
    # nominal 10 ms tick as the filter's rate compensation does (slew_rate_compensation, ratio <= 10); REF's hard
    # slew box keeps it <= max_qddot_delta (0.5) except where the slew yields to the state box.
    dtq = np.diff(qs[:, 0])
    step = np.abs(np.diff(qs[:, 1:], axis=0)).max(1) / np.clip(dtq / 0.01, 1.0, 10.0)
    exe.update(slew_step_p50=round(float(np.percentile(step, 50)), 3),
               slew_step_p99=round(float(np.percentile(step, 99)), 3), slew_step_max=round(float(step.max()), 3),
               slew_exceed_frac=round(float(np.mean(step > 0.5 + 1e-3)), 4))
# torque saturation flags of the experiment logger
sat = None
import glob
lg = glob.glob(rd + '/logger/*/experiment_log.csv')
if lg:
    import csv
    with open(lg[0]) as f:
        rr = csv.reader(f); hdr = next(rr); ix = [hdr.index(f'tau_sat_{k}') for k in range(1, 8) if f'tau_sat_{k}' in hdr]
        it = hdr.index('t') if 't' in hdr else None
        vals = [[float(r[k]) for k in ix] for r in rr if len(r) == len(hdr)]
    if vals:
        V = np.array(vals); sat = round(float(np.mean(np.any(V > 0.5, axis=1))), 4)

# ── assemble ─────────────────────────────────────────────────────────────────
pent = cl.get('pentagon') or {}
out = dict(
    cell=rd.split('/')[-1], sim_ok=bool(cres.get('ok')), timed_out=bool(cres.get('timed_out')),
    qp_rate_ok=cl.get('qp_rate_ok'), leftovers=bool(cres.get('leftovers')),
    duration_s=float(cres.get('duration_s', 0)),
    qp_hz=round(float(cl.get('qp_rate_hz') or float('nan')), 2), rtf=round(float(cl.get('rtf') or float('nan')), 3),
    tracking=dict(track_rms=round(float(np.sqrt(np.mean(track ** 2))), 4), track_p95=round(float(np.percentile(track, 95)), 4),
                  cont_rms=round(float(np.sqrt(np.mean(off ** 2))), 4), cont_max=round(float(off.max()), 4),
                  on_frac=round(float(on.mean()), 4), prog_ratio=round(fwd_on / max(ref_adv, 1e-9), 4),
                  laps_done=int(np.floor(fwd_on / (2 * np.pi))), on_path_laps=round(fwd_on / (2 * np.pi), 3),
                  net_laps=round(float((th[-1] - th[0]) * dirn / (2 * np.pi)), 3), ref_laps=round(ref_adv / (2 * np.pi), 3),
                  coverage=round(cov, 3), rejoin_mean=round(nanmean(rej), 3), rejoin_max=round(max(rej), 3) if rej else float('nan'),
                  scorer_pentagon_rms=round(float(pent.get('rms_m', float('nan'))), 4)),
    safety=dict(min_gap=round(float(gw.min()), 4), t_below=round(float(dtw[gw < D_SAFE].sum()), 3),
                viol_depth=round(float(max(0.0, D_SAFE - gw.min())), 4), viol_int=round(float(np.sum(viol * dtw)), 5),
                contacts=contacts, scorer_contact=bool(cl.get('contact')),
                perc_min=round(float(np.nanmin(dmin_p)), 4) if np.isfinite(dmin_p).any() else float('nan'),
                perc_err_mean=round(float(perr.mean()), 4) if len(perr) else float('nan'),
                perc_err_max_optimistic=round(float(perr.max()), 4) if len(perr) else float('nan'),
                sc_min=round(float(sc.min()), 4), sc_below_margin_s=round(float(dt_sc[sc < 0.02].sum()), 3),
                sigma_min=round(float(sig[:, 1].min()), 4) if len(sig) else float('nan'),
                sigma_below_floor_s=round(float((sig[:, 1] < 0.05).sum() * 0.05), 3) if len(sig) else float('nan'),
                qlim_margin=round(float(qmarg.min()), 4),
                reflex_verdict=cl.get('reflex_verdict'), reflex_trips=cl.get('reflex_trips_whole_run'),
                rate_clips=cl.get('rate_clips')),
    circumvention=dict(n_enc=len(encs), n_obstructing=n_ob, **{f'n_{k}': v for k, v in cnt.items()},
                       circ_rate=round(cnt['circumvention'] / n_ob, 3) if n_ob else float('nan'),
                       stop_frac=round(frac('stop'), 3) if n_ob else float('nan'),
                       retreat_frac=round(frac('retreat'), 3) if n_ob else float('nan'),
                       shortcut_frac=round(frac('shortcut'), 3) if n_ob else float('nan'),
                       tan_share_mean=round(nanmean([e['tan_share'] for e in ob if np.isfinite(e['tan_share'])]), 3),
                       enc_prog_mean=round(nanmean([min(e['enc_prog'], 1.0) for e in ob]), 3),
                       skipped_deg_total=int(sum(e['skipped_deg'] for e in ob)),
                       retreat_depth_max=round(max([e['max_depth'] for e in ob], default=0.0), 3),
                       retreat_s=round(float(sum(e['dur'] for e in ob if e['retreat'])), 2),
                       unnec_retreat_s=round(float(unnec.sum() * DT), 2),
                       unnec_retreat_max=round(float(depth_all[other].max()) if other.any() else 0.0, 3)),
    qp=dict(full_frac=round(float(full.mean()), 4), fallback_ticks=int(fb.sum()), fallback_episodes=len(fb_eps),
            fallback_ep_mean_s=round(nanmean(fb_eps), 3), fallback_ep_max_s=round(max(fb_eps), 3) if fb_eps else 0.0,
            fault_frac=round(float(fault.mean()), 4), status_ticks=len(S),
            solve_ms_p50=round(float(np.nanpercentile(col('solve_wall_ms'), 50)), 2),
            solve_ms_p99=round(float(np.nanpercentile(col('solve_wall_ms'), 99)), 2),
            rows_max=int(np.nanmax(col('n_rows'))), **diag),
    accel=dict(**exe, tau_sat_frac=sat),
    tppc=dict(active_frac=round(float(np.mean(tp[:, 1] > 1e-3)), 3) if len(tp) else float('nan')),
    encounters=encs)
if series_out:
    np.savez(series_out, t=tg, off=off, gmin=gmin, track=track, th=th, thd=thd, H=H, PD=PDg, spd=spd,
             t_status=S[:, 0] - t_start, level=lvl, dmin_p=dmin_p,
             t_sc=t_sc - t_start, sc=sc, t_sig=sig[:, 0] - t_start if len(sig) else np.zeros(0),
             sig=sig[:, 1] if len(sig) else np.zeros(0), t_tppc=tp[:, 0] - t_start if len(tp) else np.zeros(0),
             tppc=tp[:, 1] if len(tp) else np.zeros(0), tppc_vt=tp[:, 2] if len(tp) else np.zeros(0),
             diag_t=(dg['t'] - t_start) if dg is not None else np.zeros(0),
             diag_status=dg['status'] if dg is not None else np.zeros(0))


def clean(o):
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, list):
        return [clean(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if not np.isfinite(o) else float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


print(json.dumps(clean(out)))
