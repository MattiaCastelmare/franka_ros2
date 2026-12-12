#!/usr/bin/env python3
"""MPC alone, closed loop on recorded people and real depth: where do the plan jumps come from? (2/12/2026)

The twin of the real runs for the MPC, as cbf_perception_replay.py is for the CBF: the same person, the same camera
frames, the same tracker output in every configuration, so any difference between two configurations is theirs.

INPUT   a tracker replay .npz (human_kf_consistency.py replay of an FR3 bag: the tracker's published states, the
        recorded joints, the extrinsics) and its bag (the aligned depth).

METHOD
mpc     The shipped mpc_commander, offline (mpc.yaml + the launch's profile, none by default), build every
        1/build_rate_hz and fast re-solve every tick, as with build_process: a build reads the state at its start
        and its result is installed `latency` later (the round trip, 19.5-24 ms on the robot 27/11: ~40 builds/s);
        meanwhile the fast ticks re-solve the previous build's QP. A build that comes back late starts the next one
        at once, as _poll_worker.
robot   The FR3 behind rt_torque_controller (cbf_perception_replay.FR3Plant: the twin's law on u and
        τ_ff = M u + C q̇, libfranka's limits, the motors' armature, the reflex); --ideal: a double integrator.
        The MPC reads the twin's position and velocity.
depth   real_time_distance itself on every depth frame (cbf_perception_replay.Depth): the RECORDED arm erased, the
        REPLAYED arm masked, its MultiLinkDistance delivered T_DEPTH after capture on the MPC's depth_topic.
person  the bag's HumanArmState messages, delivered at their recording time (the live arrival).
task    recorded: the recorded flange path (FK of the recorded joints) as the task preview (20 x 0.05 s), as the CBF
        replay's nominal tracks the recorded joints; circle: one loop of the robot's circle (mpc/20261127_113809,
        6 s, FK of the joints while tracking it), periodic.

OUTPUT  <out>/<name>.npz (per build: diagnostics, depth points; per tick: u, q, TCP error, gap to the person) and a
        summary line. `compare` prints the table of several runs.

USAGE (container, ROS + /ros2_ws install sourced, OMP_NUM_THREADS=1)
    S=/ros2_ws/src/franka_experiments/scripts/mpc_perception_replay.py
    # the person: a tracker replay of human_kf_consistency.py (the FR3 bags record no arm states)
    python3 $S run --replay R/cbf_final.npz --name base --out /ros2_ws/experiment_logs/replays/mpc_jumps [--set key=value ...]
    python3 $S compare /ros2_ws/experiment_logs/replays/mpc_jumps
FR3 port (12/12/2026, from kuka-thales): the person from the tracker replay's published states (delivered T_CAM after
capture), the recorded task only (the circle came from a KUKA run), the FR3 twin as the robot.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
PKG = os.path.dirname(HERE)
T_DEPTH = 0.04            # [s] capture -> /cbf/per_link_distances at the MPC (as the CBF replay)
TICK = 0.004              # [s] the fast loop (250 Hz) and the robot step
PREVIEW_N, PREVIEW_DT = 20, 0.05   # the task preview (pick_place.yaml / circular.yaml)
T_CAM = 0.06              # [s] capture -> the arm state at the MPC (as the CBF replay)
DEFAULT_SET = dict(mpc_profile='full')   # mpc.yaml (the former profile s26 folded in, 6/12/2026)


# ═════════════════════════════════════════════════════════════════════════════
#  The bag
# ═════════════════════════════════════════════════════════════════════════════

def read_bag(path, topics):
    """{topic: [(bag time s, msg)]} of the topics (deserialised)."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='sqlite3'),
                ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        out[topic].append((t_ns * 1e-9, deserialize_message(data, cls[topic])))
    return out


class Recording:
    """A tracker replay (cbf_perception_replay.Recording) as the MPC replay needs it: what Depth reads (name,
    bag, extrinsics, shift), the recorded joints and the published arm states as HumanArmState messages
    (bag time of arrival, side, msg), in order."""

    def __init__(self, path, bag_dir=''):
        from cbf_perception_replay import Recording as TrackerRecording
        from std_msgs.msg import Header
        from franka_experiments.utils.human_utils import build_arm_state_msg
        from cbf_perception_replay import stamp_msg
        r = TrackerRecording(path, bag_dir)
        self.rec = r
        self.name, self.bag, self.R_cb, self.t_cb, self.shift = r.name, r.bag, r.R_cb, r.t_cb, r.shift
        self.jt, self.jq = r.jt, r.jq
        self.arms = []
        for side in r.sides:
            pub = r.pub[side]
            for f in np.flatnonzero(pub['pub']):
                valid = np.asarray(pub['valid'][f], bool)
                cov = pub['cov'][f]
                msg = build_arm_state_msg(
                    pub['pos'][f], pub['vel'][f], np.where(valid, 1.0, 0.0), valid, valid, np.zeros(4),
                    Header(stamp=stamp_msg(r.t[f])), 'fr3_link0',
                    covariances=(cov[0], cov[1], cov[2]), frames_seen=pub['seen'][f])
                self.arms.append((r.t[f] + T_CAM, side, msg))
        self.arms.sort(key=lambda x: x[0])
        self.t0, self.t1 = max(r.t0, self.jt[0]) + 1.0, min(r.t1, self.jt[-1]) - 1.5

    def joints_at(self, t):
        return np.array([np.interp(t, self.jt, self.jq[:, j]) for j in range(self.jq.shape[1])])


# ═════════════════════════════════════════════════════════════════════════════
#  One closed-loop run
# ═════════════════════════════════════════════════════════════════════════════

def run(args):
    os.environ.setdefault('ROS_DOMAIN_ID', str(90 + (os.getpid() % 9)))
    import pinocchio as pin
    import rclpy
    from rclpy.clock import ClockType
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import JointState
    from cbf_perception_replay import Depth, HumanRows, Kin, _Sink
    from franka_experiments.nodes.mpc_commander import MPCCommander
    from cbf_perception_replay import FR3Plant, capsule_frames
    from franka_experiments.utils.constants import FR3_JOINT_NAMES as JOINT_NAMES
    from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg
    import yaml

    os.makedirs(args.out, exist_ok=True)
    scratch = os.path.join(args.out, '_scratch')
    os.makedirs(scratch, exist_ok=True)
    wall0 = time.monotonic()
    rclpy.init()
    rec = Recording(args.replay, args.bag_dir)

    # ── the MPC: mpc.yaml, the profile, the --set overrides ──
    sets = dict(DEFAULT_SET)
    for item in args.set or []:
        k, v = item.split('=', 1)
        sets[k] = yaml.safe_load(v)
    profile = sets.pop('mpc_profile')
    params = {}
    if profile and profile != 'full':
        prof = yaml.safe_load(open(os.path.join(PKG, 'config', f'mpc_{profile}.yaml')))
        params.update(prof['mpc_commander']['ros__parameters'])
    latency = float(sets.pop('latency', args.latency))
    params.update(dict(build_process=False, fast_rate_hz=250.0, build_rate_hz=50.0, qddot_safe_topic='',
                       task_clock_topic='', depth_topic='/cbf/per_link_distances' if not args.no_depth else ''))
    if args.no_human:
        params['human_enabled'] = False
    params.update(sets)
    node = MPCCommander(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.get_logger().set_level(40)
    node.destroy_timer(node.timer)
    if getattr(node, 'fast_timer', None) is not None:
        node.destroy_timer(node.fast_timer)
    diags = []

    class DiagSink:
        def publish(self, msg):
            diags.append(msg)
    node.pub = node.sp_pub = node.plan_pub = _Sink()
    node.diag_pub = DiagSink()
    node.fast_takes_command = latency > 0.0     # a build hands over to the fast ticks, as in the build process
    # the build's solution, for the slack of each family of rows (human/depth, table, speed, workspace, self-coll.)
    pr = node.problem
    _diag = pr._diagnose

    def _diagnose(x, *a, **kw):
        pr._last_x = None if x is None else np.array(x, dtype=float)
        return _diag(x, *a, **kw)
    pr._diagnose = _diagnose
    rowlog = []              # per build (with --rowlog): the rows of set_human_rows (k, d̄, margin, depth?)
    _shr = pr.set_human_rows

    def _set_human_rows(k, a, d_bar, margin, q_bar_k, branch=0, push=None, d_rate=None):
        if args.rowlog:
            dpt = np.zeros(len(np.ravel(d_bar)), bool) if push is None else ~np.asarray(push, bool)
            rowlog[-1].append((k, np.ravel(d_bar).copy(), np.ravel(margin).copy(), dpt,
                               np.zeros(len(dpt)) if d_rate is None else np.ravel(d_rate).copy()))
        return _shr(k, a, d_bar, margin, q_bar_k, branch, push, d_rate)
    pr.set_human_rows = _set_human_rows
    timing = {}              # --timing: name -> [calls, seconds] of the build's parts (the build only)
    in_build = [False]
    if args.timing:
        def timed(obj, name, label):
            fn = getattr(obj, name)

            def wrapper(*a, **kw):
                if not in_build[0]:
                    return fn(*a, **kw)
                w = time.perf_counter()
                try:
                    return fn(*a, **kw)
                finally:
                    rec_ = timing.setdefault(label, [0, 0.0])
                    rec_[0] += 1
                    rec_[1] += time.perf_counter() - w
            setattr(obj, name, wrapper)
        for name in ('kinematics', 'human_arms', 'sphere_rows', 'depth_points', 'depth_spheres', 'tcp_targets',
                     'sample_task_reference', 'self_collision_rows'):
            timed(node, name, name)
        for name in ('begin_cycle', 'add_tracking_term', 'set_human_rows', 'set_table_rows', 'set_workspace_rows',
                     'set_sc_rows', 'set_speed_rows', 'solve', 'rollout', 'shift_plan', 'first_input'):
            timed(pr, name, 'problem.' + name)
        if node.branch is not None:
            timed(node.branch, 'references', 'branch.references')
            timed(node.branch, 'update_lambda', 'branch.update_lambda')
        for side, f in node.humans.forecasters.items():
            timed(f, 'forecast', 'forecast')
            timed(f, 'add_to_calibration', 'forecast.calibration')
    fam = [('human', pr.nu, pr.is_table), ('table', pr.is_table, pr.is_speed), ('speed', pr.is_speed, pr.is_ws),
           ('ws', pr.is_ws, pr.is_sc), ('sc', pr.is_sc, pr.is_slew)]

    class Clock:
        t = 0.0

        def now(self):
            return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)
    clock = Clock()
    node.get_clock = lambda: clock

    # ── perception ──
    hr = HumanRows(['left', 'right'])
    links = list(dict.fromkeys(list(hr.robot_cfg['segment_links']) + list(capsule_frames())))
    # the control points on the arm's 7 joints (the MPC's model carries the fingers too), as the CBF's model
    from franka_experiments.utils.kinematics import build_urdf_no_hand
    kin = Kin(pin.buildModelFromUrdf(build_urdf_no_hand()), links)
    depth = None if args.no_depth else Depth(rec, scratch, args.erase_margin)
    t0 = rec.t0 + args.start
    t1 = rec.t1 if not args.duration else min(rec.t1, t0 + args.duration)

    # ── the task preview ──
    qf = pin.neutral(node.robot.model)
    data = node.robot.model.createData()

    def fk(q):
        qf[node.robot.arm_q_idx] = q
        pin.framesForwardKinematics(node.robot.model, data, qf)
        M = data.oMf[node.robot.ee_frame_id]
        return M.translation.copy(), M.rotation.copy()
    def ref(ts):
        poses = [fk(rec.joints_at(t)) for t in ts]
        return (np.array([p for p, _ in poses]),
                np.array([Rotation.from_matrix(r).as_quat() for _, r in poses]))
    q_start = rec.joints_at(t0)

    # ── the robot ──
    plant = FR3Plant(q_start, twin=not args.ideal)
    q, qd = q_start.copy(), np.zeros(q_start.size)

    # ── event queues ──
    arm_i = next((i for i, a in enumerate(rec.arms) if a[0] >= t0 - 0.5), len(rec.arms))
    d_iter = depth.frames(t0 - T_DEPTH) if depth is not None else iter(())
    d_next = next(d_iter, None)
    d_pending = []          # (delivery time, msg)
    q_hist_t, q_hist_q = [], []

    def q_replayed_at(stamp):
        if not q_hist_t:
            return q_start
        i = int(np.clip(np.searchsorted(q_hist_t, stamp), 0, len(q_hist_t) - 1))
        return q_hist_q[i]

    FIELDS = ('fast_problem', 'U', 't_plan', 't0_build', 't_solve', 'fast_ready', 't_build', 'failures')
    pending_build = None     # (install time, fields)
    next_build = t0
    n = int((t1 - t0) / TICK)
    nj = q_start.size
    log_tick = dict(t=np.zeros(n), u=np.zeros((n, nj), np.float32), q=np.zeros((n, nj), np.float32),
                    qd=np.zeros((n, nj), np.float32), err=np.zeros(n, np.float32), gap=np.full(n, np.inf, np.float32))
    builds = []             # per build: t, wall ms, depth points (n), closest depth sphere per cp (signature)
    gap_now = np.inf
    arm_caps = {}            # side -> (time, capsules of its last published state)
    clock.t = t0 - 1e-3
    js = JointState(name=list(JOINT_NAMES))
    for k in range(n):
        t = t0 + k * TICK
        clock.t = t
        # person states up to now
        while arm_i < len(rec.arms) and rec.arms[arm_i][0] <= t:
            _, side, msg = rec.arms[arm_i]
            arm_i += 1
            if side in node.humans.latest_arm_states:
                node.arm_state_cb(msg, side)
                arm_caps[side] = (t, hr.capsules({side: _arm_tuple(msg)}))
        # depth frames captured up to now - T_DEPTH (processed at the replayed arm of their capture)
        while d_next is not None and d_next[0] + T_DEPTH <= t:
            st, img, msg = d_next
            q_rec = rec.joints_at(st)
            q_rep = q_replayed_at(st)
            tr_rec, tr_rep = kin.transforms(q_rec), kin.transforms(q_rep)
            out, _, _ = depth.process(img, msg, tr_rec, tr_rep, hr.control_points(tr_rec), hr.control_points(tr_rep))
            if out is not None:
                d_pending.append((st + T_DEPTH, out))
            d_next = next(d_iter, None)
        while d_pending and d_pending[0][0] <= t:
            node.depth_cb(d_pending.pop(0)[1])
        # joint state (the twin's) and the task preview
        js.position, js.velocity = q.tolist(), qd.tolist()
        node.latest_joint_state = (js, clock.now())
        node.latest_q = (q.copy(), qd.copy())
        node.last_qdot = qd.copy()
        if k % 2 == 0:          # the task at 125 Hz (100 live)
            P, Qt = ref(t + PREVIEW_DT * np.arange(PREVIEW_N))
            msg = make_ee_trajectory_msg(node.ee_frame, PREVIEW_N, PREVIEW_DT)
            fill_ee_trajectory_msg(msg, clock.now().to_msg(), P, orientations=Qt)
            node.latest_task_trajectory = (msg, clock.now())
        # a build result due
        if pending_build is not None and pending_build[0] <= t:
            for f, v in pending_build[1].items():
                setattr(node, f, v)
            late = pending_build[2]
            pending_build = None
            if late:
                next_build = t
        # the gap to the person (the published states, < 0.3 s old) at 50 Hz
        if k % 5 == 0:
            caps = [c for tc, cs in arm_caps.values() if t - tc < 0.3 for c in cs]
            gap_now = hr.gap(hr.control_points(kin.transforms(q)), caps) if caps else np.inf
        # a build
        if pending_build is None and t >= next_build - 1e-9:
            before = {f: getattr(node, f) for f in FIELDS}
            w0 = time.perf_counter()
            dpts = node.obstacles.depth_points(clock.now())
            pr._last_x = None
            rowlog.append([])
            in_build[0] = True
            node.control_loop()
            in_build[0] = False
            wall = 1e3 * (time.perf_counter() - w0)
            x = pr._last_x
            slack = [float(x[a:b].max()) if x is not None and b > a else 0.0 for _, a, b in fam]
            if args.rowlog:
                rowlog[-1] = (rowlog[-1], None if x is None else x[pr.nu:pr.is_table].copy(),
                              None if x is None else x[:pr.nu].copy())
            builds.append((t, wall, len(dpts), dpts[:8, :3].ravel().tolist() + [np.nan] * (24 - 3 * min(len(dpts), 8)),
                           slack))
            if latency > 0.0:
                after = {f: getattr(node, f) for f in FIELDS}
                for f, v in before.items():
                    setattr(node, f, v)
                pending_build = (t + latency, after, latency >= node.build_period - 1e-9)
            next_build = t + node.build_period
        # the fast tick
        node.fast_loop()
        u = np.asarray(node.u_prev, dtype=float)
        # the robot: rt_torque_controller + the FR3 (or the double integrator)
        q, qd = plant.step(u, TICK, t - t0)
        q, qd = q.copy(), qd.copy()
        q_hist_t.append(t)
        q_hist_q.append(q.copy())
        p_ref, _ = ref([t])
        p_now, _ = fk(q)
        log_tick['t'][k], log_tick['u'][k], log_tick['q'][k], log_tick['qd'][k] = t - t0, u, q, qd
        log_tick['err'][k] = np.linalg.norm(p_ref[0] - p_now)
        log_tick['gap'][k] = gap_now
        if args.progress and k % 2500 == 0:
            print(f'  {args.name} {t - t0:6.1f}/{t1 - t0:.0f} s  wall {time.monotonic() - wall0:.0f} s', flush=True)

    D = {f: np.array([getattr(m, f) for m in diags]) for f in
         ('solved', 'solve_time_ms', 'human_rows', 'human_binding', 'human_clearance', 'max_slack',
          'accel_saturation', 'input_step', 'plan_change', 'lambda_human')}
    D['t'] = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in diags]) - t0
    B = np.array([(b[0] - t0, b[1], b[2], *b[4]) for b in builds])
    Bpts = np.array([b[3] for b in builds], dtype=float)
    path = os.path.join(args.out, f'{args.name}.npz')
    np.savez_compressed(path, **{f'tick_{k}': v for k, v in log_tick.items()}, **{f'diag_{k}': v for k, v in D.items()},
                        build=B, build_pts=Bpts, meta=json.dumps(dict(bag=rec.name, replay=os.path.abspath(args.replay), ideal=bool(args.ideal), reflexes=plant.reflexes, task='recorded', set=args.set,
                                                                      latency=latency, depth=not args.no_depth,
                                                                      human=not args.no_human, wall_s=time.monotonic() - wall0)))
    print(summary_line(args.name, path), flush=True)
    if args.timing and builds:
        nb = len(builds)
        total = float(np.mean([b[1] for b in builds]))
        print(f'build {total:.2f} ms mean over {nb} builds; parts (ms per build, calls per build):')
        for label, (calls, sec) in sorted(timing.items(), key=lambda x: -x[1][1]):
            print(f'   {label:28s} {1e3 * sec / nb:6.2f} ms  {calls / nb:6.1f}')
        print(f'   {"(rest)":28s} {total - 1e3 * sum(v[1] for v in timing.values()) / nb:6.2f} ms')
    if args.rowlog:
        import pickle
        with open(os.path.join(args.out, f'{args.name}.rows.pkl'), 'wb') as fh:
            pickle.dump(dict(rowlog=rowlog, K=pr.n_pairs, N=pr.n_steps, d_target=node.settings.d_safe + node.settings.delta,
                             plan_change=D['plan_change'], t=B[:, 0]), fh)
    node.destroy_node()
    rclpy.shutdown()


def _arm_tuple(msg):
    """(pos, vel, valid, cov, seen) for HumanRows.capsules; cov in fill_track_fields' order (P_pp, P_vv, P_pv)."""
    from franka_experiments.utils.human_utils import extract_human_covariances, extract_human_keypoints
    pos, vel = extract_human_keypoints(msg)[:2]
    P_pp, P_vv, P_pv, _ = extract_human_covariances(msg)
    return (np.asarray(pos), np.asarray(vel), np.asarray(msg.keypoint_valid, dtype=bool), (P_pp, P_vv, P_pv),
            np.asarray(msg.frames_seen))


# ═════════════════════════════════════════════════════════════════════════════
#  Metrics
# ═════════════════════════════════════════════════════════════════════════════

def metrics(path):
    d = np.load(path, allow_pickle=False)
    meta = json.loads(str(d['meta']))
    t, u, err, gap = d['tick_t'], d['tick_u'].astype(float), d['tick_err'], d['tick_gap']
    dur = t[-1] - t[0]
    du = np.abs(np.diff(u, axis=0)).max(axis=1)            # per 4 ms tick
    pc, ist, slack, rows = d['diag_plan_change'], d['diag_input_step'], d['diag_max_slack'], d['diag_human_rows']
    td = d['diag_t']
    jumps = np.flatnonzero(pc > 0.5)
    ch = np.flatnonzero(np.diff(rows) != 0) + 1
    near = np.array([np.min(np.abs(td[ch] - td[j])) <= 0.15 if len(ch) else False for j in jumps])
    far = gap > 0.5
    # chattering: reversals of the command's direction (Δu sign changes with |Δu| > 0.02 per tick), per joint, per s
    du_s = np.diff(u, axis=0)
    rev = 0
    for j in range(u.shape[1]):
        x = du_s[np.abs(du_s[:, j]) > 0.02, j]
        rev += int(np.sum(np.sign(x[1:]) != np.sign(x[:-1])))
    jerk_rms = float(np.sqrt(np.mean((du_s / 0.004) ** 2)))
    B = d['build']
    return dict(
        dur=dur, builds_s=len(B) / dur, build_ms=float(np.median(B[:, 1])) if len(B) else np.nan,
        jumps_min=60 * len(jumps) / dur, at_rowchange=100 * near.mean() if len(near) else 0.0,
        at_slack=100 * np.mean(slack[jumps] > 1e-4) if len(jumps) else 0.0,
        pc_p99=float(np.percentile(pc, 99)), istep_p99=float(np.percentile(ist, 99)),
        du_p99=float(np.percentile(du, 99)), du_max=float(du.max()), du_gt1=100 * float(np.mean(du > 1.0)),
        err_far_p50=1e3 * float(np.median(err[far])) if far.any() else np.nan,
        err_far_p95=1e3 * float(np.percentile(err[far], 95)) if far.any() else np.nan,
        gap_min=float(np.min(gap)), gap_p5=float(np.percentile(gap[np.isfinite(gap)], 5)) if np.isfinite(gap).any() else np.nan,
        lt10=100 * float(np.mean(gap < 0.10)), solve_p99=float(np.percentile(d['diag_solve_time_ms'], 99)),
        failed=int(np.sum(~d['diag_solved'].astype(bool))), wall=meta.get('wall_s', np.nan),
        rev_s=rev / dur, jerk_rms=jerk_rms)


COLS = [('jumps_min', 'jumps/min', '{:8.0f}'), ('at_rowchange', '@rows%', '{:6.0f}'), ('at_slack', '@slack%', '{:7.0f}'),
        ('pc_p99', 'plan p99', '{:8.2f}'), ('istep_p99', 'u0step99', '{:8.2f}'), ('du_p99', 'du4ms99', '{:7.3f}'),
        ('du_gt1', 'du>1%', '{:6.2f}'), ('rev_s', 'rev/s', '{:6.1f}'), ('jerk_rms', 'jerkrms', '{:7.1f}'), ('err_far_p50', 'errfar50', '{:8.1f}'), ('err_far_p95', 'errfar95', '{:8.1f}'),
        ('gap_min', 'gapmin', '{:6.3f}'), ('gap_p5', 'gap p5', '{:6.3f}'), ('lt10', '<10cm%', '{:6.1f}'),
        ('build_ms', 'build', '{:5.1f}'), ('failed', 'fail', '{:4d}')]


def summary_line(name, path):
    m = metrics(path)
    return f'{name:34s} ' + ' '.join(fmt.format(m[k]) for k, _, fmt in COLS)


def cmd_compare(args):
    print(f'{"run":34s} ' + ' '.join(f'{h:>{len(fmt.format(0))}s}' for _, h, fmt in COLS))
    for path in sorted(glob.glob(os.path.join(args.dir, '*.npz'))):
        try:
            print(summary_line(os.path.splitext(os.path.basename(path))[0], path))
        except Exception as exc:  # noqa: BLE001
            print(f'{os.path.basename(path)}: {exc}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--replay', required=True, help='human_kf_consistency.py replay .npz')
    r.add_argument('--bag-dir', default='', help='directory of the bags (default: path in the .npz)')
    r.add_argument('--ideal', action='store_true', help='a double integrator instead of the FR3 twin')
    r.add_argument('--name', required=True)
    r.add_argument('--out', default='/ros2_ws/experiment_logs/replays/mpc_jumps')
    r.add_argument('--set', action='append', help='mpc_commander parameter key=value (mpc_profile=..., latency=...)')
    r.add_argument('--latency', type=float, default=0.022, help='[s] build round trip (0 = in place)')
    r.add_argument('--start', type=float, default=0.0)
    r.add_argument('--duration', type=float, default=0.0)
    r.add_argument('--erase-margin', type=float, default=0.04)
    r.add_argument('--no-depth', action='store_true')
    r.add_argument('--no-human', action='store_true')
    r.add_argument('--progress', action='store_true')
    r.add_argument('--timing', action='store_true', help='time the parts of the build')
    r.add_argument('--rowlog', action='store_true', help='keep every distance row of every build (<name>.rows.pkl)')
    c = sub.add_parser('compare')
    c.add_argument('dir')
    args = ap.parse_args(argv)
    if args.cmd == 'run':
        run(args)
    else:
        cmd_compare(args)


if __name__ == '__main__':
    main()
