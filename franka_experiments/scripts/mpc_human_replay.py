#!/usr/bin/env python3
"""Recorded people against the MPC, closed loop and paired: CV forecast vs frozen arm,
with and without the CBF shield downstream.

Every configuration sees the same person, the same task and the same perception output,
so the differences between them are the configuration's alone (cbf_human_replay.py does
the same for the CBF alone, and this script reuses its recording and perception).

INPUT
-----
A replay .npz of ``human_kf_consistency.py replay``: the HumanArmStates the real tracker
published on a lab bag, the measured keypoints and the robot joints of the recording.

METHOD
------
task     The TCP path of the RECORDED arm (forward kinematics of its joints), published
         to the MPC as its task preview: the motion the person reacted to.
         --task pick_place: the real pick_place_qddot_commander instead, reference_only
         as easy_torque runs it behind the MPC, ticked at its rate_hz on the replayed arm
         (warm-up, ramp, task clock, checkpoint resume): its preview is the MPC's task, and
         the arm starts where the recording does (home, in the lab bags).
mpc      The real mpc_commander node (its control_loop, mpc.yaml), on an isolated ROS
         domain with every publisher replaced by a sink and its clock driven from here.
         It receives the joint state every cycle and each HumanArmState T_CAM after its
         capture stamp, as on the robot.
arm      Double integrator at the CBF's qp_rate_hz; the MPC's q̈ is held between its
         cycles (dt of mpc.yaml). --plant-delay-s D: each q̈ reaches the arm D after its
         cycle (the loop's own time on the robot), the previous one acting until then.
shield   +cbf: the CBF of cbf_human_replay (shipped ConstraintBuilder and QP,
         fr3_control.yaml, prediction rows off) filters the held q̈, and its output is
         handed back to the MPC as the q̈ in force (its qddot_safe subscription). +shield: the same
         with config/cbf_shield.yaml on top, as easy_torque runs it behind the MPC. Rows are rebuilt at cbf_update_rate_hz, robot-only rows
         included when nobody is near (perception keeps publishing empty frames).
truth    The measured keypoints (median of 3, no filter): every configuration is scored
         against them.

Approach events are the intervals where the measured person comes within EVENT_GAP of the
RECORDED arm: they do not depend on the configuration, so the closest point of each event
and the distance at which the MPC first reacted are compared event by event (paired).

With a shield, every tick where it changes the MPC's q̈ by more than SHIELD_ACTIVE is
attributed to what asked for it: a family of rows the MPC's q̈ violates (obs = the human
barrier, cap = retreat caps, spd = link speed caps, sc, qlim, sing), the slew limit
(max_qddot_delta from the previous output), the other limits of the box (q̈, q̇, q), or
only the objective biases (tangential, evasion).

The person is open loop: in the lab they reacted to the recorded arm, not to this one.

USAGE (inside the ROS container, workspace sourced, this checkout on PYTHONPATH)
--------------------------------------------------------------------------------
    python3 scripts/human_kf_consistency.py replay /bags/cbf_final --out cbf_final.npz
    python3 scripts/mpc_human_replay.py cbf_final.npz \\
        --configs static prediction static+cbf prediction+cbf [--shift-m 0.15]

Configs: <static|prediction|learned>[+cbf|+shield][[key=value,...]], the brackets overriding
mpc.yaml keys of that configuration only, e.g. prediction+shield[input_delay_s=0.018,slack_linear=1e4]
or learned+shield[margin_mode=conformal,forecast_model=/path/not_trained_on_this_bag.npz].
With --task pick_place a key of pick_place.yaml that mpc.yaml does not have overrides the task,
e.g. prediction+shield[resume_at_checkpoint=true].
pd+cbf (with --task pick_place): no MPC, the commander's own PD q̈ through the CBF with
fr3_control.yaml (soft prediction rows on), as easy_torque commander:=pd control_mode:=cbf;
the shield columns are then the CBF's own activity, e.g. pd+cbf[rot_err_max=0.0].
--shift-m D moves the person D metres toward the robot (a stress test: the lab people mostly
kept clear of the arm). --cbf-set '{"key": v}' overrides fr3_control.yaml keys of the shield
(to try a looser one).
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import yaml

# Isolated graph: the replayed MPC must never reach a robot's topics
os.environ['ROS_DOMAIN_ID'] = os.environ.get('REPLAY_DOMAIN_ID', '88')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.clock import ClockType  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.time import Time  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cbf_scenarios as cs  # noqa: E402
from cbf_human_replay import T_CAM, HumanDistance, Recording, events  # noqa: E402
from cbf_human_scenarios import easy_torque_params  # noqa: E402
from human_kf_consistency import _Sink  # noqa: E402
from franka_msgs.msg import HumanArmState  # noqa: E402
from franka_experiments.nodes.mpc_commander import MPCCommander  # noqa: E402
from franka_experiments.nodes.pick_place_qddot_commander import PickPlaceQddotCommander  # noqa: E402
from franka_experiments.utils.cbf_qp_assembly import build_row_rhs  # noqa: E402
from franka_experiments.utils.cbf_state_rows import (  # noqa: E402
    GROUP_NAMES, NV, JointSnap, ObstacleSnap)
from franka_experiments.utils.constants import FR3_JOINT_NAMES  # noqa: E402
from franka_experiments.utils.human_utils import make_ee_trajectory_msg, fill_ee_trajectory_msg  # noqa: E402

EVENT_GAP = 0.40       # [m] an approach: the person within this of the recorded arm (MPC d_activate)
REACTION_WINDOW_S = 1.0  # a binding MPC row up to this long before an event counts as its reaction
SHIELD_ACTIVE = 0.5    # [rad/s²] ‖q̈_safe − q̈_mpc‖ above this = the shield changed the command
ROW_TOL = 1e-3         # [m/s²] the MPC's q̈ violates a CBF row by more than this
PREVIEW_STEP, PREVIEW_POINTS = 0.02, 40   # task preview handed to the MPC (0.8 s)
OP_TOL, OP_DWELL = 0.02, 0.3   # [m], [s] an operation: the TCP this close to the bottom of pick / place this long
CAUSES = list(GROUP_NAMES) + ['limits', 'slew', 'bias']


class ReplayClock:
    """Stands in for the node's clock: the replay sets the time."""

    def __init__(self):
        self.t = 0.0

    def now(self):
        return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)


def stamp(t):
    return Time(nanoseconds=int(round(t * 1e9)), clock_type=ClockType.ROS_TIME).to_msg()


def parse_config(config):
    """'prediction+shield[input_delay_s=0.018,resume_at_checkpoint=true]'
    -> ('prediction', 'shield', {'input_delay_s': 0.018}, {'resume_at_checkpoint': True}).

    The values take the type of the mpc.yaml key they override, or of the pick_place.yaml
    one (the task's overrides) for a key mpc.yaml does not have.
    """
    name, _, brackets = config.partition('[')
    human_mode, _, shield = name.partition('+')
    if human_mode not in ('static', 'prediction', 'learned', 'pd') or shield not in ('', 'cbf', 'shield'):
        raise SystemExit(f'unknown config {config}')
    if human_mode == 'pd' and shield != 'cbf':
        raise SystemExit(f'{config}: pd runs as easy_torque commander:=pd control_mode:=cbf, write pd+cbf')
    defaults = {}
    for name in ('mpc', 'pick_place'):
        with open(os.path.join(cs.PKG, 'config', f'{name}.yaml')) as f:
            defaults[name] = {k: v for section in yaml.safe_load(f).values() for k, v in section.items()}
    mpc_set, task_set = {}, {}
    for item in filter(None, brackets.rstrip(']').split(',')):
        key, _, value = (part.strip() for part in item.partition('='))
        name = 'mpc' if key in defaults['mpc'] else 'pick_place'
        if key not in defaults[name]:
            raise SystemExit(f'{config}: {key} is not a key of mpc.yaml or pick_place.yaml')
        default = defaults[name][key]
        if isinstance(default, bool):
            value = value.lower() == 'true'
        elif isinstance(default, (int, float)):
            value = type(default)(value)
        (mpc_set if name == 'mpc' else task_set)[key] = value
    return human_mode, shield, mpc_set, task_set


def make_mpc(human_mode, mpc_set):
    """A real MPCCommander (mpc.yaml with mpc_set on top), sinks for publishers and a replay clock."""
    node = MPCCommander(parameter_overrides=[Parameter(k, value=v) for k, v in {**mpc_set, 'human_mode': human_mode}.items()])
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
    node.destroy_timer(node.timer)   # control_loop is called from here
    node.pub = node.sp_pub = node.plan_pub = node.diag_pub = _Sink()
    clock = ReplayClock()
    node.get_clock = lambda: clock
    return node, clock


def make_task(clock, task_set, reference_only=True):
    """The real pick & place commander: the MPC's task (reference_only) or, for pd, the arm's
    nominal q̈ itself; sinks, replay clock."""
    params = {**task_set, 'reference_only': reference_only}
    node = PickPlaceQddotCommander(parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
    node.destroy_timer(node.timer)   # _tick is called from here
    for name in ('pub', '_sp_pub', '_phase_pub', '_cycle_pub', '_ref_pub', '_clock_pub', '_traj_pub'):
        setattr(node, name, _Sink())
    node.get_clock = lambda: clock
    node.t0 = node._js_stamp = clock.now()
    return node


def arm_state_msg(pub, frame, t_cap):
    """The HumanArmState the tracker published at this frame (cbf_human_replay's arrays)."""
    msg = HumanArmState()
    msg.header.stamp = stamp(t_cap)
    msg.header.frame_id = 'fr3_link0'
    valid = pub['valid'][frame]
    pos = np.nan_to_num(pub['pos'][frame])
    vel = np.nan_to_num(pub['vel'][frame])
    for i, name in enumerate(('shoulder', 'elbow', 'wrist', 'hand')):
        point, velocity = getattr(msg, name), getattr(msg, f'{name}_vel')
        point.x, point.y, point.z = (float(c) for c in pos[i])
        velocity.x, velocity.y, velocity.z = (float(c) for c in vel[i])
    cov = np.nan_to_num(pub['cov'][frame])   # P_pp, P_vv, P_pv
    msg.position_covariance = cov[0].ravel().tolist()
    msg.velocity_covariance = cov[1].ravel().tolist()
    msg.position_velocity_covariance = cov[2].ravel().tolist()
    msg.keypoint_valid = [bool(v) for v in valid]
    msg.measured = [bool(v) for v in pub['measured'][frame]]
    msg.frames_seen = [int(s) for s in pub['seen'][frame]]
    msg.confidence = float(pub['conf'][frame])
    msg.valid = bool(np.any(valid))
    return msg


def task_path(node, rec, t0, t1):
    """TCP path of the recorded joints on a 100 Hz grid: (times, positions, Slerp)."""
    times = np.arange(t0, t1 + 1.0, 0.01)
    q = np.stack([np.interp(times, rec.jt, rec.jq[:, j]) for j in range(NV)], axis=1)
    positions, rotations = [], []
    for q_k in q:
        positions.append(node.robot.tcp_position(q_k))
        rotations.append(node.robot.kin.data.oMf[node.robot.ee_frame_id].rotation.copy())
    return times, np.array(positions), Slerp(times, Rotation.from_matrix(np.array(rotations)))


def run(rec, config, *, t_start=0.0, duration=0.0, cbf_set=None, plant_delay=0.0, task='recorded'):
    human_mode, shield, mpc_set, task_set = parse_config(config)
    if task_set and task != 'pick_place':
        raise SystemExit(f'{config}: pick_place.yaml keys need --task pick_place')
    pd = human_mode == 'pd'                # the CBF alone behind the PD task commander
    if pd and task != 'pick_place':
        raise SystemExit(f'{config}: pd needs --task pick_place')
    # Behind the MPC the shield has no prediction rows; alone, the CBF runs fr3_control.yaml's
    P = easy_torque_params('soft' if pd else 'off')
    overrides = {}
    if shield == 'shield':
        with open(os.path.join(cs.PKG, 'config', 'cbf_shield.yaml')) as f:
            overrides = yaml.safe_load(f)['cbf_safety_filter']['ros__parameters']
    for key, value in {**overrides, **(cbf_set or {})}.items():
        if not hasattr(P, key):
            raise SystemExit(f'--cbf-set: {key} is not a key of fr3_control.yaml')
        setattr(P, key, value)
    F = cs.Filter(P)                       # kinematics for the scoring, and the shield
    hd = HumanDistance(F, rec.sides)
    node, clock = make_mpc('prediction' if pd else human_mode, mpc_set)   # pd: kinematics only
    dt = F.dt
    every_rows = max(1, int(round(P.qp_rate_hz / P.cbf_update_rate_hz)))   # also the scoring rate
    every_mpc = max(1, int(round(node.dt / dt)))
    t0 = rec.t0 + t_start
    t1 = rec.t1 if not duration else min(rec.t1, t0 + duration)
    ts = t0 + np.arange(int((t1 - t0) / dt)) * dt
    q_ref, dq_ref, _ = rec.reference(ts)
    tb = ts[::every_rows]
    truth = rec.truth(tb)
    if task == 'pick_place':
        commander = make_task(clock, task_set, reference_only=not pd)
        every_task = max(1, int(round(1.0 / (commander.rate_hz * dt))))
    else:
        commander = None
        path_t, path_p, path_R = task_path(node, rec, t0, t1)
        preview = make_ee_trajectory_msg(node.ee_frame, PREVIEW_POINTS, PREVIEW_STEP)
    js_msg = JointState(name=list(FR3_JOINT_NAMES))

    q, qdot = q_ref[0].copy(), dq_ref[0].copy()
    u = qddot = np.zeros(NV)
    pending = []                           # (time it reaches the arm, q̈) of the MPC's outputs
    safe_msg = Float64MultiArray()
    frame, latest, latest_cap, latest_conf = 0, {s: None for s in rec.sides}, None, {}
    con = None
    out = dict(gap=[], gap_ref=[], dev=[], mpc_t=[], binding=[], slack=[], change=[], causes=[], solved=[],
               tcp=[], ref=[], s_dot=[], phase=[], q=[])
    phases = []                            # with --task pick_place: the phase names in the order met
    for k, t in enumerate(ts):
        clock.t = t
        # ── perception: each published state delivered T_CAM after its capture
        while frame < len(rec.t) and rec.t[frame] + T_CAM <= t:
            for s in rec.sides:
                p = rec.pub[s]
                if p['pub'][frame]:
                    latest[s] = (p['pos'][frame], p['vel'][frame], p['valid'][frame],
                                 p['cov'][frame], p['seen'][frame])
                    latest_conf[s] = p['conf'][frame]
                    latest_cap = rec.t[frame]
                    node.arm_state_cb(arm_state_msg(p, frame, rec.t[frame]), side=s)
            frame += 1

        js_msg.position, js_msg.velocity = q.tolist(), qdot.tolist()
        # ── the task node's tick (pick_place): joint state in, preview out to the MPC
        if commander is not None and k % every_task == 0:
            commander._js_cb(js_msg)
            commander._tick()
            if commander._traj_pub.last is not None:
                node.latest_task_trajectory = (commander._traj_pub.last, clock.now())
            if commander._clock_pub.last is not None:   # a copy: the commander refills its message
                node.latest_task_clock = (Float64MultiArray(data=list(commander._clock_pub.last.data)), clock.now())
            if commander._last_phase is not None and (not phases or phases[-1] != commander._last_phase):
                phases.append(commander._last_phase)
            if pd and commander.pub.last is not None:   # its q̈ is the CBF's nominal (a copy, as above)
                pending.append((t + plant_delay, np.array(commander.pub.last.data)))
                commander.pub.last = None

        # ── MPC cycle: joint state and task preview, then the node's own control_loop
        if k % every_mpc == 0 and not pd:
            node.latest_joint_state = (js_msg, clock.now())
            node.latest_q = (q.copy(), qdot.copy())   # what joint_state_cb takes from it
            if commander is None:
                t_prev = t + PREVIEW_STEP * np.arange(PREVIEW_POINTS)
                fill_ee_trajectory_msg(
                    preview, stamp(t),
                    np.column_stack([np.interp(t_prev, path_t, path_p[:, a]) for a in range(3)]),
                    orientations=path_R(np.clip(t_prev, path_t[0], path_t[-1])).as_quat())
                node.latest_task_trajectory = (preview, clock.now())
            node.control_loop()
            pending.append((t + plant_delay, np.array(node.qddot_msg.data)))
            out['mpc_t'].append(len(out['gap']))   # scoring index of this cycle
            out['binding'].append(node.problem.diag.human_binding)
            out['slack'].append(node.problem.diag.max_slack)
            out['solved'].append(node.problem.diag.solved)

        # ── shield rows (50 Hz) and scoring, both at the current q
        if k % every_rows == 0:
            j = k // every_rows
            F.kin.update(q_ref[k], dq_ref[k], with_jdot=True)
            true_caps = hd.truth_capsules(truth, j)
            out['gap_ref'].append(hd.gap(hd.control_points(), true_caps))
            F.kin.update(q, qdot, with_jdot=True)
            cps = hd.control_points()
            out['gap'].append(hd.gap(cps, true_caps))
            tcp = node.robot.tcp_position(q).copy()
            if commander is None:
                ref = np.array([np.interp(t, path_t, path_p[:, a]) for a in range(3)])
            else:
                position = commander._ref_msg.pose.position
                ref = np.array([position.x, position.y, position.z]) if phases else tcp
                started = commander._running and commander._last_phase != 'STARTUP_RAMP'
                out['s_dot'].append(commander._clock_msg.data[1] if started else np.nan)
                out['phase'].append(len(phases) - 1)
            out['dev'].append(float(np.linalg.norm(tcp - ref)))
            out['tcp'].append(tcp)
            out['q'].append(q.copy())
            out['ref'].append(ref)
            if shield:
                caps = hd.capsules(latest) if latest_cap is not None else []
                obs = ()
                if caps:
                    conf = np.mean([latest_conf[s] for s in rec.sides if latest[s] is not None])
                    obs = hd.obstacles(hd.message(cps, caps, conf))
                con = F.builder.build(JointSnap(q=q, qdot=qdot, stamp=t),
                                      ObstacleSnap(items=obs, stamp=t, t_cap=latest_cap or t), t)

        # ── the arm: the MPC's q̈ once it arrives, through the shield with +cbf
        while pending and pending[0][0] <= t + 1e-9:
            u = pending.pop(0)[1]
        qddot_prev, qddot = qddot, u
        if shield:
            qddot, _, nom, _, _ = F.tick(t, con, q, qdot, u)
            change = float(np.linalg.norm(qddot - u))
            causes = np.zeros(len(CAUSES), dtype=bool)
            if change > SHIELD_ACTIVE:
                if con is not None:
                    h_qp, _ = build_row_rhs(con, qdot, qdot, k0=P.k0_cbf, k1=P.k1_cbf,
                                            retreat_horizon=P.retreat_cap_horizon_s,
                                            speed_horizon=P.link_speed_horizon_s)
                    violated = con.A @ u + h_qp < -ROW_TOL
                    for g in np.unique(con.group[violated]):
                        causes[int(g)] = True
                # The box is the slew window intersected with the limits: outside the window
                # it is the slew, inside it but outside the box it is the limits
                slew = P.slew_box_enabled and bool(np.any(np.abs(u - qddot_prev) > P.max_qddot_delta + 1e-6))
                outside = bool(np.any(u < F.box_lb[:NV] - 1e-6) or np.any(u > F.box_ub[:NV] + 1e-6))
                causes[-3], causes[-2] = outside and not slew, slew
                causes[-1] = not causes[:-1].any() and float(np.linalg.norm(nom - u)) > 1e-3
            out['change'].append(change)
            out['causes'].append(causes)
            if node.qddot_safe_topic and not pd:   # what the node's subscription would receive
                safe_msg.data = qddot.tolist()
                node.latest_qddot_safe = (safe_msg, clock.now())
        qdot = qdot + qddot * dt
        q = q + qdot * dt
    node.destroy_node()
    if commander is not None:
        commander.destroy_node()
    res = {key: np.asarray(v) for key, v in out.items()}
    res['solved'] = res['solved'].astype(bool)   # empty with pd
    res.update(dt_score=dt * every_rows, dt=dt, d_safe=P.d_safe, delta=node.settings.delta,
               config=config, phases=phases,
               bottoms=np.array([commander.trajectory.pick_down, commander.trajectory.place_down])
               if commander is not None and commander.trajectory is not None else np.zeros((0, 3)))
    return res


def score(r, ev):
    dt, d_safe, delta = r['dt_score'], r['d_safe'], r['delta']
    gap, fin = r['gap'], np.isfinite(r['gap'])
    pad = int(round(0.5 / dt))
    bind_idx = r['mpc_t'][r['binding'] > 0]
    ev_min, ev_react = [], []
    for a, b in ev:
        window = np.where(fin[a:b + pad], gap[a:b + pad], np.inf)
        i_min = a + int(np.argmin(window))
        ev_min.append(float(window.min()))
        first = bind_idx[(bind_idx >= a - REACTION_WINDOW_S / dt) & (bind_idx <= i_min)]
        ev_react.append(float(gap[first[0]]) if first.size and np.isfinite(gap[first[0]]) else np.nan)
    s = dict(
        min_gap=float(gap[fin].min()) if fin.any() else np.inf,
        inside_s=float(np.sum(fin & (gap < d_safe)) * dt),
        inside_delta_s=float(np.sum(fin & (gap < d_safe + delta)) * dt),
        dev_mean=float(np.mean(r['dev'])), dev_p95=float(np.percentile(r['dev'], 95)),
        slack_cycles=int(np.sum(r['slack'] > 1e-3)), failed_cycles=int(np.sum(~r['solved'])),
        ev_min=np.array(ev_min), ev_react=np.array(ev_react))
    if r['phases']:
        # The task's progress: operations done (descent, wait and ascent at pick or place, an
        # interrupted one redone counts once), interruptions and time with the reference
        # stopped, moves to a checkpoint, TCP path length. With checkpoints the reference
        # restarts from the TCP, so dev and the stopped time are smaller by construction.
        done = [p for p in r['phases'] if p.startswith('WAIT_AFTER_ASCENT')]
        stopped = r['s_dot'] < 0.1
        # Geometric, the same for every resume policy (with the clock off the phases run on
        # whether the arm got there or not): a visit = the TCP within OP_TOL of the bottom of
        # pick (0) or place (1) for OP_DWELL; a part moved = a pick visit, then a place visit
        visits = []
        for b, bottom in enumerate(r['bottoms']):
            near = np.linalg.norm(r['tcp'] - bottom, axis=1) < OP_TOL
            edges = np.flatnonzero(np.diff(np.r_[0, near.astype(int), 0]))
            visits += [(a, b) for a, e in zip(edges[::2], edges[1::2]) if (e - a) * dt >= OP_DWELL]
        holding, moved = False, 0
        for _, b in sorted(visits):
            if b == 0:
                holding = True
            elif holding:
                holding, moved = False, moved + 1
        s.update(operations=len(done), stalled_s=float(np.sum(stopped) * dt),
                 picks=sum(b == 0 for _, b in visits), places=sum(b == 1 for _, b in visits), moved=moved,
                 stalls=int(np.sum(stopped[1:] & ~stopped[:-1])),
                 recoveries=sum(p.startswith('RECOVER') for p in r['phases']),
                 path_m=float(np.sum(np.linalg.norm(np.diff(r['tcp'], axis=0), axis=1))))
    if r['change'].size:
        # Ticks where the shield changed the MPC's q̈, near the person or not
        per_score = int(round(r['dt_score'] / r['dt']))
        near = np.repeat(fin & (gap < EVENT_GAP), per_score)[:r['change'].size]
        active = r['change'] > SHIELD_ACTIVE
        s['shield_s'] = float(active.sum() * r['dt'])
        s['shield_near_s'] = float((active & near).sum() * r['dt'])
        s['near_s'] = float(near.sum() * r['dt'])
        s['shield_causes'] = {c: float(r['causes'][active, i].mean()) if active.any() else 0.0
                              for i, c in enumerate(CAUSES)}
        s['shield_causes_near'] = {c: float(r['causes'][active & near, i].mean())
                                   if (active & near).any() else 0.0 for i, c in enumerate(CAUSES)}
    return s


def paired(scores, key, base, label, unit=100.0, suffix='cm'):
    for c, s in scores.items():
        if c == base:
            continue
        diff = s[key] - scores[base][key]
        diff = diff[np.isfinite(diff)]
        if diff.size:
            print(f'   {label}, {c} − {base}: {unit * np.mean(diff):+.1f} {suffix} on average '
                  f'(median {unit * np.median(diff):+.1f}, worst {unit * np.min(diff):+.1f}, best '
                  f'{unit * np.max(diff):+.1f}); larger in {int(np.sum(diff > 0.005))}, smaller in '
                  f'{int(np.sum(diff < -0.005))} of {diff.size}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('replays', nargs='+', help='human_kf_consistency.py replay .npz files')
    ap.add_argument('--configs', nargs='+', default=['static', 'prediction'])
    ap.add_argument('--start-s', type=float, default=0.0)
    ap.add_argument('--duration-s', type=float, default=0.0)
    ap.add_argument('--shift-m', type=float, default=0.0,
                    help='stress test: move the person this far toward the robot base')
    ap.add_argument('--cbf-set', default='', help='JSON of fr3_control.yaml keys for the shield')
    ap.add_argument('--plant-delay-s', type=float, default=0.0,
                    help="each MPC q̈ reaches the arm this long after its cycle (the loop's own time)")
    ap.add_argument('--task', choices=('recorded', 'pick_place'), default='recorded',
                    help='recorded = the TCP path of the recorded arm; pick_place = the real task node')
    ap.add_argument('--traces', default='',
                    help='write each run (TCP, reference, gap, clock rate, phases) to <this>_<bag>_<config>.npz')
    ap.add_argument('--json', default='', help='write every score here')
    args = ap.parse_args(argv)
    cbf_set = json.loads(args.cbf_set) if args.cbf_set else None
    if cbf_set:
        print(f'shield overrides: {cbf_set}')
    rclpy.init()
    dump = {}
    for path in args.replays:
        rec = Recording(path)
        print(f'\n== {rec.name}: {rec.t1 - rec.t0:.0f} s, sides {rec.sides}')
        if args.shift_m:
            rec.shift_toward_robot(args.shift_m)
            print(f'   person moved {100 * args.shift_m:.0f} cm toward the robot base')
        results = {c: run(rec, c, t_start=args.start_s, duration=args.duration_s, cbf_set=cbf_set,
                          plant_delay=args.plant_delay_s, task=args.task) for c in args.configs}
        if args.traces:
            for c, r in results.items():
                tag = ''.join(ch if ch.isalnum() else '_' for ch in c)
                np.savez(f'{args.traces}_{rec.name}_{tag}.npz', dt=r['dt_score'], tcp=r['tcp'], ref=r['ref'],
                         gap=r['gap'], s_dot=r['s_dot'], phase=r['phase'], phases=np.array(r['phases']),
                         bottoms=r['bottoms'], q=r['q'])
        first = results[args.configs[0]]
        ev = events(first['gap_ref'], first['dt_score'], EVENT_GAP)
        print(f'   {len(ev)} approach events (person within {EVENT_GAP:.2f} m of the recorded arm), '
              f'd_safe {first["d_safe"]:.2f} m, MPC target d_safe+δ {first["d_safe"] + first["delta"]:.2f} m')
        scores = {c: score(r, ev) for c, r in results.items()}
        w = max(18, *(len(c) for c in args.configs))
        print(f"   {'config':{w}s} {'min gap':>8s} {'<d_safe':>8s} {'<+δ':>7s} {'react d':>8s} "
              f"{'dev mean':>9s} {'dev p95':>8s} {'slack cyc':>9s} {'shield':>7s} {'near':>12s}")
        for c, s in scores.items():
            react = np.nanmedian(s['ev_react']) if np.isfinite(s['ev_react']).any() else np.nan
            shield = (f"{s['shield_s']:6.1f}s {s['shield_near_s']:5.1f}/{s['near_s']:4.1f}s"
                      if 'shield_s' in s else f"{'–':>7s} {'–':>12s}")
            print(f"   {c:{w}s} {100 * s['min_gap']:+7.1f}c {s['inside_s']:7.2f}s {s['inside_delta_s']:6.2f}s "
                  f"{100 * react:7.1f}c {100 * s['dev_mean']:7.1f}cm {100 * s['dev_p95']:6.1f}cm "
                  f"{s['slack_cycles']:9d} {shield}")
        if args.task == 'pick_place':
            for c, s in scores.items():
                print(f"   {c}: {s['moved']} parts moved ({s['picks']} picks, {s['places']} places reached), "
                      f"task {s['operations']} pick/place operations by phase, reference stopped "
                      f"{s['stalls']} times for {s['stalled_s']:.1f} s, {s['recoveries']} moves to a checkpoint, "
                      f"TCP path {s['path_m']:.1f} m")
        paired(scores, 'ev_min', args.configs[0], 'closest point per event')
        paired(scores, 'ev_react', args.configs[0], 'distance at the first binding row')
        for c, s in scores.items():
            if 'shield_causes_near' in s:
                print(f'   {c}: shield active near the person, asked by: '
                      + ', '.join(f'{name} {100 * v:.0f}%' for name, v in s['shield_causes_near'].items() if v > 0.005))
                print(f'   {c}: shield active anywhere, asked by: '
                      + ', '.join(f'{name} {100 * v:.0f}%' for name, v in s['shield_causes'].items() if v > 0.005))
        dump[rec.name] = {c: {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in s.items()}
                          for c, s in scores.items()}
        dump[rec.name]['events'] = [[int(a), int(b)] for a, b in ev]
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(dump, f, indent=1)
    rclpy.shutdown()

if __name__ == '__main__':
    main()