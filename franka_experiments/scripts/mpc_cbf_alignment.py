#!/usr/bin/env python3
"""MPC vs CBF alignment: which CBF row families would correct the MPC's commands, and by how much (2/12/2026).

The shield behind the MPC should act only on surprises (latency, model error, a new obstacle). This measures the
opposite: on a recorded MPC-ALONE run (its bag: the arm, the MPC's /qddot_nom, the person and the depth stream), the
shipped cbf_safety_filter is run OPEN LOOP on exactly the states and commands of the recording, as it would sit
behind that MPC, and every correction ‖q̈_safe − q̈_nom‖ is attributed to the row families that cause it.

INPUT   a bag recorded with commander:=mpc control_mode:=nominal (MPC alone, rosbag_record): /NS_1/franka/joint_states
        (the state the CBF reads), /NS_1/qddot_nom, /human/per_link_distances (human_distance, live), the aligned
        depth and /tf_static (the camera calibration of the run). FR3 port 12/12/2026 (from kuka-thales).
METHOD
filter  cbf_safety_filter itself (cbf_perception_replay.Filter): fr3_control.yaml + cbf_shield.yaml + the profile
        (--cbf-profile, s19 = F3n) + what easy_torque passes behind the MPC. Its own rebuild (50 Hz) and QP tick
        (300 Hz), clock driven here.
depth   real_time_distance itself on every depth frame at the RECORDED arm of its capture (open loop: the replayed
        arm IS the recorded one, nothing to erase), delivered T_DEPTH after capture as source 0.
person  the bag's /human/per_link_distances, delivered at their recording time, as source 1.
attribution, every --cf-every QP ticks, fresh converged solves of the tick's own QP (same objective, same box):
        box     no rows at all: what the hard box (velocity, position braking, slew) alone does to the nominal
        only F  box + the rows of family F alone: what F demands on its own (beyond the box)
        loo F   all rows but F: how much the correction drops without F
        Families: person (human_distance rows), depth (real_time_distance rows), sc, qlim, sing, ws, pred, cap, spd.
mpc     the MPC's own diagnostics of that run (human_clearance: min of d + T·ḣ − (d_safe + δ + m) over its rows).

OUTPUT  <out>/<name>.npz (per counterfactual sample) and a summary.

USAGE (container, ROS + /ros2_ws install sourced, OMP_NUM_THREADS=1)
    S=/ros2_ws/src/franka_experiments/scripts/mpc_cbf_alignment.py
    python3 $S run --bag BAG_DIR --mpc-log /ros2_ws/experiment_logs/mpc/RUN --name NAME --out /ros2_ws/experiment_logs/replays/alignment
    python3 $S report /ros2_ws/experiment_logs/replays/alignment/NAME.npz
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
PKG = os.path.dirname(HERE)
STATE_TOPIC = '/NS_1/franka/joint_states'
NOM_TOPIC = '/NS_1/qddot_nom'
HUMAN_TOPIC = '/human/per_link_distances'
T_DEPTH = 0.04
FAMILIES = ('person', 'depth', 'sc', 'qlim', 'sing', 'ws', 'pred', 'cap', 'spd')
# The CBF's hard box, built up in stages as cbf_hard_limits.hard_accel_box composes it, then the slew box
BOX_STAGES = ('accel', 'velocity', 'envelope', 'position', 'slew')
STAGE_NAMES = ('accel', 'velocity', 'envelope', 'position', 'rows', 'slew')


def state_boxes(node, q, qd) -> dict:
    """(lb, ub) of the CBF's box after each stage: static accel limits; + the velocity cap (relax_s approach);
    + the firmware position-based velocity envelope; + our position braking curve (= the node's box before
    the slew, step 4 of _qp_tick)."""
    from franka_experiments.utils.cbf_hard_limits import hard_accel_box
    P = node.P
    far = np.full_like(q, 1e3)
    common = dict(acc_lb=node._lb, acc_ub=node._ub, qdot_max=node._qdot_max, v_margin=P.velocity_box_margin,
                  q_margin=P.position_margin_rad, brake_eta=P.position_brake_eta, dt=node._dt_qp,
                  relax_dt=P.state_box_relax_s, clip_to_limits=P.accel_box_clip_to_limits, brake_acc=node._brake_acc)
    out = {'accel': (node._lb.copy(), node._ub.copy())}
    out['velocity'] = hard_accel_box(q, qd, q_min=-far, q_max=far, firmware_envelope=False, **common)
    out['envelope'] = hard_accel_box(q, qd, q_min=-far, q_max=far, firmware_envelope=True, **common)
    out['position'] = hard_accel_box(q, qd, q_min=node._q_min, q_max=node._q_max, firmware_envelope=True, **common)
    return out


def cbf_params(profile: str, extra: dict) -> dict:
    """The overrides easy_torque gives cbf_safety_filter behind the MPC: cbf_shield.yaml, cbf_<profile>.yaml, args."""
    import yaml
    params = {}
    files = ['cbf_shield.yaml'] + ([f'cbf_{profile}.yaml'] if profile and profile != 'full' else [])
    for name in files:
        doc = yaml.safe_load(open(os.path.join(PKG, 'config', name))) or {}
        params.update(doc.get('cbf_safety_filter', {}).get('ros__parameters', {}) or {})
    params.update(obstacle_velocity_source='tracker', enable_vobs_in_hdot=False,
                  extra_distance_topics=[HUMAN_TOPIC])
    params.update(extra)
    return params


def row_families(con) -> np.ndarray:
    """Family name per row of the snapshot (person / depth split by the source prefix '1:' of the label)."""
    from franka_experiments.utils.cbf_state_rows import GROUP_NAMES, G_CAP, G_OBS, G_PRED, G_SPD
    out = []
    for g, lbl in zip(con.group, con.links):
        name = GROUP_NAMES[int(g)]
        if g in (G_OBS, G_CAP, G_SPD, G_PRED):
            core = str(lbl)
            for p in ('pred:', 'cap:', 'spd:'):
                if core.startswith(p):
                    core = core[len(p):]
            if g == G_OBS:
                name = 'person' if core.startswith('1:') else 'depth'
        out.append(name)
    return np.array(out)


class BagRecording:
    """What cbf_perception_replay.Depth needs of a bag (name, path, the camera extrinsics of its /tf_static)."""

    def __init__(self, bag):
        from scipy.spatial.transform import Rotation
        self.bag = os.path.abspath(bag)
        self.name = os.path.basename(os.path.normpath(bag))
        self.shift = np.zeros(3)
        tf = [m for _, msg in read_topics(self.bag, ['/tf_static'])['/tf_static'] for m in msg.transforms
              if m.child_frame_id == 'camera_color_optical_frame']
        if not tf:
            raise SystemExit(f'{bag}: no camera_color_optical_frame in /tf_static')
        r, t = tf[-1].transform.rotation, tf[-1].transform.translation
        self.R_cb = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
        self.t_cb = np.array([t.x, t.y, t.z])


def read_topics(bag, topics):
    from mpc_perception_replay import read_bag
    return read_bag(bag, topics)


def run(args):
    os.environ.setdefault('ROS_DOMAIN_ID', '77')
    import rclpy
    from cbf_perception_replay import Depth, Filter, HumanRows, Kin
    from franka_experiments.utils.constants import FR3_JOINT_NAMES as JOINT_NAMES
    from cbf_perception_replay import capsule_frames
    from franka_experiments.utils.cbf_state_rows import NV, G_OBS
    rclpy.init()
    scratch = tempfile.mkdtemp(prefix='align_')
    wall0 = time.monotonic()
    rec = BagRecording(args.bag)
    msgs = read_topics(rec.bag, [STATE_TOPIC, NOM_TOPIC, HUMAN_TOPIC])
    st_t, st_q, st_v = [], [], []
    for t, m in msgs[STATE_TOPIC]:
        idx = {n: i for i, n in enumerate(m.name)}
        if all(n in idx for n in JOINT_NAMES) and len(m.velocity) == len(m.name):
            st_t.append(t)
            st_q.append([m.position[idx[n]] for n in JOINT_NAMES])
            st_v.append([m.velocity[idx[n]] for n in JOINT_NAMES])
    st_t, st_q, st_v = np.array(st_t), np.array(st_q), np.array(st_v)
    nom_t = np.array([t for t, _ in msgs[NOM_TOPIC]])
    nom_u = np.array([list(m.data) for _, m in msgs[NOM_TOPIC]])
    humans = msgs[HUMAN_TOPIC]
    print(f'{rec.name}: {len(st_t)} states, {len(nom_t)} nominals, {len(humans)} person frames', flush=True)

    params = cbf_params(args.cbf_profile, dict(kv.split('=', 1) for kv in args.set) if args.set else {})
    for k, v in list(params.items()):
        if isinstance(v, str):
            try:
                params[k] = float(v) if '.' in v or 'e' in v else int(v)
            except ValueError:
                pass
    F = Filter(params, two_stage=False, cf_pred=False)
    P = F.P
    hr = HumanRows(['left', 'right'])
    links = list(dict.fromkeys(list(hr.robot_cfg['segment_links']) + list(capsule_frames())))
    kin = Kin(F.kin.model, links)
    depth = None if args.no_depth else Depth(rec, scratch, erase_margin=0.0)
    if depth is not None:
        depth.erase_recorded_arm = lambda img, tr, cps: img      # open loop: the arm masked is the recorded one

    dt = F.dt
    every = max(1, int(round(P.qp_rate_hz / P.cbf_update_rate_hz)))
    t0 = max(st_t[0], nom_t[0]) + 1.0 + args.start
    t1 = min(st_t[-1], nom_t[-1]) - 0.5
    if args.duration:
        t1 = min(t1, t0 + args.duration)
    n = int((t1 - t0) / dt)
    ts = t0 + np.arange(n) * dt
    h_ptr = int(np.searchsorted([t for t, _ in humans], t0 - 0.5))
    d_iter = depth.frames(t0 - T_DEPTH) if depth is not None else iter(())
    d_next = next(d_iter, None)
    d_pending = []

    def state_at(t):
        i = max(int(np.searchsorted(st_t, t, side='right')) - 1, 0)
        return st_q[i], st_v[i]

    # per counterfactual sample
    rec_out = {k: [] for k in ('t', 'nom', 'u', 'u_box', 'only', 'loo', 'slack', 'd_obs', 'n_rows', 'fam_rows',
                               'infl', 'infl_fam', 'level', 'stage', 'joints_box', 'q', 'qd')}
    nF = len(FAMILIES)
    shield_all = np.zeros(n)
    for k, t in enumerate(ts):
        # perception in arrival order
        while h_ptr < len(humans) and humans[h_ptr][0] <= t:
            F.deliver(t, humans[h_ptr][1], 1)
            h_ptr += 1
        while d_next is not None and d_next[0] + T_DEPTH <= t:
            stp, img, msg = d_next
            q_c, _ = state_at(stp)
            tr = kin.transforms(q_c)
            out, _, _ = depth.process(img, msg, tr, tr, hr.control_points(tr), hr.control_points(tr))
            if out is not None:
                d_pending.append((stp + T_DEPTH, out))
            d_next = next(d_iter, None)
        while d_pending and d_pending[0][0] <= t:
            F.deliver(t, d_pending.pop(0)[1], 0)
        q, qd = state_at(t)
        j = int(np.searchsorted(nom_t, t, side='right')) - 1
        nom = nom_u[j] if j >= 0 else np.zeros(NV)
        if k % every == 0:
            F.rebuild(t, q, qd)
        u, slack = F.tick(t, q, qd, nom)
        shield_all[k] = float(np.linalg.norm(u - nom))
        if k % args.cf_every or F.qp is None:
            continue
        G, h_qp, u_qp, lb, ub = F.qp
        con = F.node._con
        if G is None or con is None or G.shape[0] < con.group.size:
            fams = np.array([], dtype=str)
            G_r = h_r = None
        else:
            m = con.group.size
            G_r, h_r = G[:m], h_qp[:m]
            fams = row_families(con)
        # The box in stages (each projection = clip: the QP's q̈ block is the identity)
        boxes = state_boxes(F.node, q, qd)
        lb_s, ub_s = lb.copy(), ub.copy()            # the QP's box (q̈ then the slacks) ...
        lb_s[:NV], ub_s[:NV] = boxes['position']     # ... with the full state box, before the slew
        n_fail = 0
        stage = {}
        prev = nom
        for name in BOX_STAGES[:-1]:
            c = np.clip(nom, *boxes[name])
            stage[name] = float(np.linalg.norm(c - prev))   # what THIS stage adds
            prev = c
        u_state = prev                                       # nominal projected on the state box
        # rows on the state box (no slew): the barrier's own share; the slew's = live − that
        x_all = F.fresh(G_r, h_r, lb_s, ub_s) if G_r is not None else None
        if G_r is not None and x_all is None:
            raise RuntimeError(f't={t:.3f}: the all-rows solve on the state box failed')
        u_rows = x_all[:NV] if x_all is not None else u_state
        stage['rows'] = float(np.linalg.norm(u_rows - u_state))
        stage['slew'] = float(np.linalg.norm(u - u_rows))
        joints_box = [(np.abs(np.clip(nom, *boxes[n]) - nom) > 1e-6) for n in BOX_STAGES[:-1]]
        only, loo = np.full(nF, np.nan), np.full(nF, np.nan)
        u_box = u_state
        for fi, fam in enumerate(FAMILIES):
            sel = fams == fam
            if not sel.any():
                only[fi] = loo[fi] = 0.0
                continue
            xo = F.fresh(G_r[sel], h_r[sel], lb_s, ub_s)
            if xo is not None:
                only[fi] = float(np.linalg.norm(xo[:NV] - u_state))
            if x_all is not None:
                rest = ~sel
                xl = F.fresh(G_r[rest], h_r[rest], lb_s, ub_s) if rest.any() else None
                u_l = xl[:NV] if xl is not None else (u_state if not rest.any() else None)
                if u_l is not None:
                    loo[fi] = float(np.linalg.norm(u_rows - u_l))
        # inflation of the tightest obstacle row: measured gap − d_safe − h̄ (what the CBF adds to the distance)
        infl, infl_fam = np.nan, ''
        if fams.size:
            obs = np.flatnonzero(con.group == G_OBS)
            if obs.size:
                i = obs[np.argmin(con.h_bar[obs])]
                infl_fam = fams[i]
                infl = float(con.d_obs_min - P.d_safe - con.h_bar[i]) if np.isfinite(con.d_obs_min) else np.nan
        rec_out['t'].append(t)
        rec_out['nom'].append(nom)
        rec_out['u'].append(u)
        rec_out['u_box'].append(u_box)
        rec_out['only'].append(only)
        rec_out['loo'].append(loo)
        rec_out['slack'].append(slack)
        rec_out['d_obs'].append(float(con.d_obs_min) if con is not None else np.inf)
        rec_out['n_rows'].append(int(fams.size))
        rec_out['fam_rows'].append([int(np.count_nonzero(fams == f)) for f in FAMILIES])
        rec_out['infl'].append(infl)
        rec_out['infl_fam'].append(infl_fam)
        rec_out['level'].append(int(F.node._last_level))
        rec_out['stage'].append([stage[n] for n in STAGE_NAMES])
        rec_out['joints_box'].append(np.array(joints_box))
        rec_out['q'].append(q)
        rec_out['qd'].append(qd)
        if k % int(10.0 / dt) == 0:
            print(f'  t+{t - t0:5.1f} s  shield {np.mean(shield_all[max(0, k - 300):k + 1]):.2f}  '
                  f'wall {time.monotonic() - wall0:.0f} s', flush=True)
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, args.name + '.npz')
    np.savez_compressed(path, families=np.array(FAMILIES), dt_qp=dt, cf_every=args.cf_every,
                        ts=ts, shield_all=shield_all, params=repr(params), bag=args.bag,
                        mpc_log=args.mpc_log or '',
                        **{k: np.array(v) for k, v in rec_out.items()})
    print(f'saved {path} ({time.monotonic() - wall0:.0f} s)')
    report(path)


def _mpc_diag(path):
    if not path or not os.path.exists(os.path.join(path, 'experiment_mpc_diagnostics.csv')):
        return None
    rows = list(csv.DictReader(open(os.path.join(path, 'experiment_mpc_diagnostics.csv'))))
    rows = [r for r in rows if None not in r.values()]
    f = lambda c: np.array([float(r[c]) if r[c] not in ('', 'nan') else np.nan for r in rows])
    return dict(t=f('timestamp'), rows=f('human_rows'), clearance=f('human_clearance'),
                max_slack=f('max_slack'), plan_change=f('plan_change'))


def pct(x):
    return f'{100.0 * x:5.1f}%'


def report(path):
    z = np.load(path, allow_pickle=True)
    fams = list(z['families'])
    sh = z['shield_all']
    dt = float(z['dt_qp'])
    T = len(sh) * dt
    print(f'\n=== {os.path.basename(path)} ({z["bag"]}): {T:.0f} s open loop, {len(z["t"])} attribution samples')
    print(f'shield ‖q̈_safe − q̈_nom‖: p50 {np.median(sh):.2f} p90 {np.percentile(sh, 90):.2f} p99 {np.percentile(sh, 99):.2f}'
          f' rad/s²; time > 0.5 {pct((sh > 0.5).mean())}, > 2 {pct((sh > 2).mean())}, > 5 {pct((sh > 5).mean())}')
    nom, u = z['nom'], z['u']
    corr = np.linalg.norm(u - nom, axis=1)
    e_tot = (corr ** 2).sum()
    stg = z['stage']
    print('correction in stages (energy of each stage own step / energy of the whole correction; '
          'stages chained, so the shares need not add to 100 %):')
    for i, name in enumerate(STAGE_NAMES):
        print(f'  {name:9s} {pct((stg[:, i] ** 2).sum() / e_tot)}   samples where it acts > 0.5 rad/s²: '
              f'{pct((stg[:, i] > 0.5).mean())}')
    jb = z['joints_box']          # (n, stages, joints)
    for si, name in enumerate(BOX_STAGES[:-1]):
        if jb[:, si].any():
            print(f'    {name}: clips joint ' + ', '.join(f'j{j + 1} {pct(jb[:, si, j].mean())}' for j in range(jb.shape[2])
                                                       if jb[:, si, j].mean() > 0.005))
    only, loo = z['only'], z['loo']
    print('rows on the state box, by family | ticks with rows | "only F" energy / total | "without F" drop / total | ticks F alone > 1')
    fr = z['fam_rows']
    for i, f in enumerate(fams):
        has = fr[:, i] > 0
        if not has.any():
            continue
        print(f'  {f:6s}   {pct(has.mean())}           {pct(np.nansum(only[:, i] ** 2) / e_tot)}                '
              f'{pct(np.nansum(loo[:, i] ** 2) / e_tot)}                {pct((only[:, i] > 1).mean())}')
    infl = z['infl']
    ifam = z['infl_fam']
    for f in ('person', 'depth'):
        m = (ifam == f) & np.isfinite(infl)
        if m.any():
            print(f'  tightest obstacle row {f}: CBF inflation (measured gap − d_safe − h̄) p50 {np.median(infl[m]) * 100:.1f}'
                  f' p90 {np.percentile(infl[m], 90) * 100:.1f} cm  [{m.sum()} samples]')
    md = _mpc_diag(str(z['mpc_log']))
    if md is not None and len(md['t']):
        t = z['t']
        j = np.clip(np.searchsorted(md['t'], t), 1, len(md['t']) - 1)
        clr = md['clearance'][j]
        big = corr > 1.0
        for name, sel in (('CBF corrects > 1', big), ('CBF quiet', ~big)):
            c = clr[sel & np.isfinite(clr)]
            if c.size:
                print(f'  {name:17s}: MPC clearance p10/p50/p90 {np.percentile(c, 10) * 100:+.1f}/{np.median(c) * 100:+.1f}/'
                      f'{np.percentile(c, 90) * 100:+.1f} cm, MPC negative (paying slack) {pct((c < -0.005).mean())}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--bag', required=True, help='the bag directory of an MPC-alone run')
    r.add_argument('--mpc-log', default='', help='its experiment_logs run (the MPC diagnostics)')
    r.add_argument('--cbf-profile', default='full')
    r.add_argument('--set', nargs='*', help='cbf_safety_filter overrides key=value')
    r.add_argument('--name', required=True)
    r.add_argument('--out', default='/ros2_ws/experiment_logs/replays/alignment')
    r.add_argument('--start', type=float, default=0.0)
    r.add_argument('--duration', type=float, default=0.0)
    r.add_argument('--cf-every', type=int, default=3, help='attribution every N QP ticks')
    r.add_argument('--no-depth', action='store_true')
    p = sub.add_parser('report')
    p.add_argument('paths', nargs='+')
    a = ap.parse_args(argv)
    if a.cmd == 'run':
        run(a)
    else:
        for path in a.paths:
            report(path)


if __name__ == '__main__':
    main()
