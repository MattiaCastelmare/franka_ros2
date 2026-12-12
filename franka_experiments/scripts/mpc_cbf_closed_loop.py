#!/usr/bin/env python3
"""MPC + CBF, closed loop on recorded people and real depth: how much does the shield bend the MPC? (2/12/2026)

The twin of a real MPC + CBF run, as mpc_perception_replay.py is for the MPC alone: the same person, the same
camera frames, the same tracker output in every configuration, so a difference between two configurations is
theirs. Made to test the shield-aware MPC (utils/shield_rows.py): the CBF's rows on the MPC's first input.

METHOD
mpc     the shipped mpc_commander offline (mpc.yaml + profile, none by default), build every 1/build_rate_hz and fast
        re-solve every tick (build_process off, the build's result installed --latency later, as
        mpc_perception_replay.py). It reads the shield's output as the q̈ in force (qddot_safe), as live.
cbf     the shipped cbf_safety_filter (cbf_perception_replay.Filter): fr3_control.yaml + cbf_shield.yaml +
        --cbf-profile + what easy_torque passes behind the MPC; rebuild at cbf_update_rate_hz, QP tick every TICK
        (4 ms, the fast loop's; live it runs at 300 Hz) on the MPC's command. With --shield-rows N its rows go to the
        MPC (publish_shield_rows; the MPC's shield_rows N) as live on /cbf/shield_rows.
robot   the FR3 behind rt_torque_controller (cbf_perception_replay.FR3Plant: the CBF's q̈ as the controller's q̈ and
        τ_ff = M q̈ + C q̇, libfranka's limits, the armature, the reflex); --ideal: a double integrator.
depth   real_time_distance on every depth frame (cbf_perception_replay.Depth, the recorded arm erased, the replayed
        one masked), delivered T_DEPTH after capture to the MPC (depth_topic) and to the CBF (source 0).
person  the tracker replay's published HumanArmState messages (mpc_perception_replay.Recording, FR3 port 12/12/2026): to the MPC as they are, to the CBF as
        human_distance's rows at the replayed arm (source 1).
task    the recorded flange path (FK of the recorded joints) as the task preview.

OUTPUT  <out>/<name>.npz per tick and a summary; `compare` prints several runs side by side.

USAGE (container, ROS + /ros2_ws install sourced, OMP_NUM_THREADS=1, ROS_DOMAIN_ID 77)
    S=/ros2_ws/src/franka_experiments/scripts/mpc_cbf_closed_loop.py
    python3 $S run --replay R/cbf_final.npz --name base --out /ros2_ws/experiment_logs/replays/shield
    python3 $S run --replay R/cbf_final.npz --name shield32 --shield-rows 32 --out /ros2_ws/experiment_logs/replays/shield
    python3 $S compare /ros2_ws/experiment_logs/replays/shield/*.npz
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
PKG = os.path.dirname(HERE)


def run(args):
    os.environ.setdefault('ROS_DOMAIN_ID', '77')
    import pinocchio as pin
    import rclpy
    import yaml
    from rclpy.clock import ClockType
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from cbf_perception_replay import Depth, Filter, HumanRows, Kin, _Sink
    from mpc_cbf_alignment import cbf_params
    from mpc_perception_replay import DEFAULT_SET, PREVIEW_DT, PREVIEW_N, T_DEPTH, TICK, Recording, _arm_tuple
    from franka_experiments.nodes.mpc_commander import MPCCommander
    from cbf_perception_replay import FR3Plant, capsule_frames
    from franka_experiments.utils.constants import FR3_JOINT_NAMES as JOINT_NAMES
    from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg
    from franka_experiments.utils.kinematics import build_urdf_no_hand

    os.makedirs(args.out, exist_ok=True)
    scratch = os.path.join(args.out, '_scratch')
    os.makedirs(scratch, exist_ok=True)
    wall0 = time.monotonic()
    rclpy.init()
    rec = Recording(args.replay, args.bag_dir)

    class Clock:
        t = 0.0

        def now(self):
            return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)
    clock = Clock()

    # ── the MPC ──
    sets = dict(DEFAULT_SET)
    for item in args.set or []:
        k, v = item.split('=', 1)
        sets[k] = yaml.safe_load(v)
    profile = sets.pop('mpc_profile')
    params = {}
    if profile and profile != 'full':
        params.update(yaml.safe_load(open(os.path.join(PKG, 'config', f'mpc_{profile}.yaml')))
                      ['mpc_commander']['ros__parameters'])
    params.update(dict(build_process=False, fast_rate_hz=250.0, build_rate_hz=50.0, qddot_safe_topic='/qddot_safe',
                       task_clock_topic='', depth_topic='/cbf/per_link_distances', shield_rows=int(args.shield_rows)))
    params.update(sets)
    node = MPCCommander(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.get_logger().set_level(40)
    for timer in list(node.timers):
        node.destroy_timer(timer)
    diags = []

    class DiagSink:
        def publish(self, msg):
            diags.append(msg)
    node.pub = node.sp_pub = node.plan_pub = _Sink()
    node.diag_pub = DiagSink()
    node.fast_takes_command = args.latency > 0.0
    node.get_clock = lambda: clock

    # ── the CBF ──
    # the QP every TICK (4 ms) here: its slew box per tick and the rate it publishes follow (live: 300 Hz)
    cparams = cbf_params(args.cbf_profile, {'qp_rate_hz': 1.0 / TICK})
    if args.shield_rows > 0:
        cparams['publish_shield_rows'] = True
    F = Filter(cparams, two_stage=False, cf_pred=False)
    F.clock = clock
    F.node.get_clock = lambda: clock
    shield_msgs = [0]

    class ShieldSink:                      # /cbf/shield_rows, straight to the MPC
        def publish(self, msg):
            shield_msgs[0] += 1
            node.shield_cb(msg)
    if F.node._shield_pub is not None:
        F.node._shield_pub = ShieldSink()
    every_cbf = max(1, int(round(1.0 / (F.P.cbf_update_rate_hz * TICK))))
    safe_msg = Float64MultiArray()

    # ── perception ──
    hr = HumanRows(['left', 'right'])
    links = list(dict.fromkeys(list(hr.robot_cfg['segment_links']) + list(capsule_frames())))
    kin = Kin(pin.buildModelFromUrdf(build_urdf_no_hand()), links)   # the arm's 7 joints, as the CBF's model
    depth = Depth(rec, scratch, args.erase_margin)
    t0 = rec.t0 + args.start
    t1 = rec.t1 if not args.duration else min(rec.t1, t0 + args.duration)

    # ── the task preview: the recorded flange path ──
    qf = pin.neutral(node.robot.model)
    data = node.robot.model.createData()

    def fk(q):
        qf[node.robot.arm_q_idx] = q
        pin.framesForwardKinematics(node.robot.model, data, qf)
        M = data.oMf[node.robot.ee_frame_id]
        return M.translation.copy(), M.rotation.copy()

    def ref(ts):
        poses = [fk(rec.joints_at(t)) for t in ts]
        return (np.array([p for p, _ in poses]), np.array([Rotation.from_matrix(r).as_quat() for _, r in poses]))
    q_start = rec.joints_at(t0)

    # ── the robot ──
    plant = FR3Plant(q_start, twin=not args.ideal)
    q, qd = q_start.copy(), np.zeros(q_start.size)

    arm_i = next((i for i, a in enumerate(rec.arms) if a[0] >= t0 - 0.5), len(rec.arms))
    d_iter = depth.frames(t0 - T_DEPTH)
    d_next = next(d_iter, None)
    d_pending = []
    q_hist_t, q_hist_q = [], []

    def q_replayed_at(stamp):
        if not q_hist_t:
            return q_start
        i = int(np.clip(np.searchsorted(q_hist_t, stamp), 0, len(q_hist_t) - 1))
        return q_hist_q[i]

    FIELDS = ('fast_problem', 'U', 't_plan', 't0_build', 't_solve', 'fast_ready', 't_build', 'failures')
    pending_build = None
    next_build = t0
    n = int((t1 - t0) / TICK)
    L = dict(t=np.zeros(n), u_mpc=np.zeros((n, q_start.size), np.float32), u_cbf=np.zeros((n, q_start.size), np.float32),
             q=np.zeros((n, q_start.size), np.float32), err=np.zeros(n, np.float32), gap=np.full(n, np.inf, np.float32),
             slack=np.zeros(n, np.float32), n_rows=np.zeros(n, np.int16), d_obs=np.full(n, np.inf, np.float32),
             sh_rows=np.zeros(n, np.int16), sh_short=np.zeros(n, np.float32))
    arm_caps = {}
    gap_now = np.inf
    js = JointState(name=list(JOINT_NAMES))
    clock.t = t0 - 1e-3
    for k in range(n):
        t = t0 + k * TICK
        clock.t = t
        # q at this tick, for the rows built now
        tr_now = None
        while arm_i < len(rec.arms) and rec.arms[arm_i][0] <= t:
            _, side, msg = rec.arms[arm_i]
            arm_i += 1
            if side in node.humans.latest_arm_states:
                node.arm_state_cb(msg, side)
            arm_caps[side] = (t, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                              hr.capsules({side: _arm_tuple(msg)}))
            # human_distance's rows for the CBF: both arms' latest capsules at the arm of now
            caps = [c for tc, _, cs in arm_caps.values() if t - tc < 0.3 for c in cs]
            tr_now = tr_now or kin.transforms(q)
            stamp = max(ts for _, ts, _ in arm_caps.values())
            F.deliver(t, hr.message(stamp, hr.control_points(tr_now), caps, 1.0), 1)
        while d_next is not None and d_next[0] + T_DEPTH <= t:
            st, img, msg = d_next
            tr_rec, tr_rep = kin.transforms(rec.joints_at(st)), kin.transforms(q_replayed_at(st))
            out, _, _ = depth.process(img, msg, tr_rec, tr_rep, hr.control_points(tr_rec), hr.control_points(tr_rep))
            if out is not None:
                d_pending.append((st + T_DEPTH, out))
            d_next = next(d_iter, None)
        while d_pending and d_pending[0][0] <= t:
            dmsg = d_pending.pop(0)[1]
            node.depth_cb(dmsg)
            F.deliver(t, dmsg, 0)
        # the CBF's geometry first (its rows reach the MPC with this rebuild, as live: 50 Hz)
        if k % every_cbf == 0:
            F.rebuild(t, q, qd)
        # joint state and task preview for the MPC
        js.position, js.velocity = q.tolist(), qd.tolist()
        node.latest_joint_state = (js, clock.now())
        node.latest_q = (q.copy(), qd.copy())
        node.last_qdot = qd.copy()
        if k % 2 == 0:
            P_, Qt = ref(t + PREVIEW_DT * np.arange(PREVIEW_N))
            tmsg = make_ee_trajectory_msg(node.ee_frame, PREVIEW_N, PREVIEW_DT)
            fill_ee_trajectory_msg(tmsg, clock.now().to_msg(), P_, orientations=Qt)
            node.latest_task_trajectory = (tmsg, clock.now())
        if pending_build is not None and pending_build[0] <= t:
            for f, v in pending_build[1].items():
                setattr(node, f, v)
            if pending_build[2]:
                next_build = t
            pending_build = None
        if k % 5 == 0:
            caps = [c for tc, _, cs in arm_caps.values() if t - tc < 0.3 for c in cs]
            gap_now = hr.gap(hr.control_points(kin.transforms(q)), caps) if caps else np.inf
        if pending_build is None and t >= next_build - 1e-9:
            before = {f: getattr(node, f) for f in FIELDS}
            node.control_loop()
            if args.latency > 0.0:
                after = {f: getattr(node, f) for f in FIELDS}
                for f, v in before.items():
                    setattr(node, f, v)
                pending_build = (t + args.latency, after, args.latency >= node.build_period - 1e-9)
            next_build = t + node.build_period
        node.fast_loop()
        u_mpc = np.asarray(node.u_prev, dtype=float)
        # the shield on the MPC's command
        u_cbf, slack = F.tick(t, q, qd, u_mpc)
        safe_msg.data = u_cbf.tolist()
        node.latest_qddot_safe = (safe_msg, clock.now())
        # the robot
        q, qd = plant.step(u_cbf, TICK, t - t0)
        q, qd = q.copy(), qd.copy()
        q_hist_t.append(t)
        q_hist_q.append(q.copy())
        p_now, _ = fk(q)
        p_ref = fk(rec.joints_at(t))[0]
        con = F.node._con
        fp = node.fast_problem
        L['t'][k], L['u_mpc'][k], L['u_cbf'][k], L['q'][k] = t - t0, u_mpc, u_cbf, q
        L['err'][k] = np.linalg.norm(p_ref - p_now)
        L['gap'][k] = gap_now
        L['slack'][k] = float(np.max(slack)) if np.size(slack) else 0.0
        L['n_rows'][k] = 0 if con is None else con.A.shape[0]
        L['d_obs'][k] = np.inf if con is None else con.d_obs_min
        if fp is not None and args.shield_rows > 0:
            L['sh_rows'][k] = fp.shield_in_use
            if node.stats.shield:
                L['sh_short'][k] = node.stats.shield[-1][1]
                node.stats.shield.clear()
        if args.progress and k % 2500 == 0:
            print(f'  {args.name} {t - t0:6.1f}/{t1 - t0:.0f} s  wall {time.monotonic() - wall0:.0f} s', flush=True)

    D = {f: np.array([getattr(m, f) for m in diags]) for f in ('plan_change', 'human_clearance', 'max_slack')}
    path = os.path.join(args.out, f'{args.name}.npz')
    np.savez_compressed(path, **{f'tick_{k}': v for k, v in L.items()}, **{f'diag_{k}': v for k, v in D.items()},
                        meta=json.dumps(dict(bag=rec.name, ideal=bool(args.ideal), reflexes=plant.reflexes, shield_rows=args.shield_rows, cbf_profile=args.cbf_profile,
                                             set=args.set, latency=args.latency, shield_msgs=shield_msgs[0],
                                             wall_s=time.monotonic() - wall0)))
    print(summary(path), flush=True)
    node.destroy_node()
    F.destroy()
    rclpy.shutdown()


def metrics(path) -> dict:
    d = np.load(path, allow_pickle=False)
    meta = json.loads(str(d['meta']))
    t = d['tick_t']
    dt = float(np.median(np.diff(t)))
    um, uc = d['tick_u_mpc'].astype(float), d['tick_u_cbf'].astype(float)
    sh = np.linalg.norm(uc - um, axis=1)
    gap = d['tick_gap']
    near = gap < 0.30
    du = np.abs(np.diff(uc, axis=0)).max(axis=1)
    pc = d['diag_plan_change']
    return dict(
        name=os.path.basename(path)[:-4], shield_rows=meta['shield_rows'], dur=t[-1] - t[0],
        shield_on=float(np.mean(sh > 0.5)), shield_2=float(np.mean(sh > 2.0)), shield_p95=float(np.percentile(sh, 95)),
        shield_energy=float(np.sum(sh ** 2) * dt),
        shield_near=float(np.mean(sh[near] > 0.5)) if near.any() else float('nan'),
        gap_min=float(np.min(gap)), gap_p5=float(np.percentile(gap[np.isfinite(gap)], 5)) if np.isfinite(gap).any()
        else float('inf'), below10=float(np.mean(gap < 0.10)), below15=float(np.mean(gap < 0.15)),
        slack_on=float(np.mean(d['tick_slack'] > 1e-3)),
        jerk_p95=float(np.percentile(du / dt, 95)), jerk_big=float(np.mean(du > 0.5 * dt * 250)),
        err_med=float(np.median(d['tick_err'])), err_far_p95=float(np.percentile(d['tick_err'][gap > 0.5], 95))
        if np.any(gap > 0.5) else float('nan'),
        plan_jumps=float(np.mean(pc > 0.5)) if pc.size else float('nan'),
        short=float(np.mean(d['tick_sh_short'] > 0.05)), rows=float(np.median(d['tick_sh_rows'])))


def summary(path) -> str:
    m = metrics(path)
    return (f"{m['name']}: shield>0.5 {100 * m['shield_on']:.1f}% (>2 {100 * m['shield_2']:.1f}%, near person "
            f"{100 * m['shield_near']:.1f}%), p95 {m['shield_p95']:.2f} rad/s², energy {m['shield_energy']:.0f}; "
            f"gap min {100 * m['gap_min']:.1f} cm p5 {100 * m['gap_p5']:.1f}, <10 cm {100 * m['below10']:.1f}%, "
            f"<15 {100 * m['below15']:.1f}%; CBF slack {100 * m['slack_on']:.1f}%; jerk p95 {m['jerk_p95']:.0f} rad/s³; "
            f"err med {1e3 * m['err_med']:.0f} mm far p95 {1e3 * m['err_far_p95']:.0f}; plan jumps "
            f"{100 * m['plan_jumps']:.1f}%; u0 short of shield rows {100 * m['short']:.1f}% (rows {m['rows']:.0f})")


def cmd_compare(args):
    for p in args.paths:
        print(summary(p))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--replay', required=True, help='human_kf_consistency.py replay .npz')
    r.add_argument('--bag-dir', default='', help='directory of the bags (default: path in the .npz)')
    r.add_argument('--ideal', action='store_true', help='a double integrator instead of the FR3 twin')
    r.add_argument('--name', required=True)
    r.add_argument('--out', default='/ros2_ws/experiment_logs/replays/shield')
    r.add_argument('--shield-rows', type=int, default=0, help='CBF rows on the MPC u_0 (0 = off)')
    r.add_argument('--cbf-profile', default='full', help="cbf_<profile>.yaml on top of the shield ('full' = none)")
    r.add_argument('--set', nargs='*', help='mpc_commander overrides key=value (mpc_profile=... too)')
    r.add_argument('--latency', type=float, default=0.02, help='[s] build -> install (round trip of the build process)')
    r.add_argument('--start', type=float, default=0.0)
    r.add_argument('--duration', type=float, default=0.0)
    r.add_argument('--erase-margin', type=float, default=0.04)
    r.add_argument('--progress', action='store_true')
    c = sub.add_parser('compare')
    c.add_argument('paths', nargs='+')
    a = ap.parse_args(argv)
    run(a) if a.cmd == 'run' else cmd_compare(a)


if __name__ == '__main__':
    main()
