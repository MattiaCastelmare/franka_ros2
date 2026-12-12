#!/usr/bin/env python3
"""CBF alone, closed loop on recorded people: depth vs depth + tracker vs depth + tracker + prediction.

Paired offline comparison of what the CBF perceives. Every configuration sees the same
person, the same reference motion, the same camera frames and the same tracker output, so
any difference between two configurations is that configuration's alone, and every
approach of the person can be compared configuration by configuration (paired).

INPUT
-----
* a tracker replay .npz of ``human_kf_consistency.py replay`` (stash "NOVELTY extras"):
  the real HumanTracker run frame by frame on a bag. Per camera frame: the HumanArmState it
  published (estimate, velocity, covariances, frames_seen), the measurements the filter
  accepted, the camera extrinsics it used and the robot joints of the recording.
  replays/kf_consistency/new/*.npz were made with the tracker committed on 16/11.
* the bag itself (its path is in the .npz, --bag-dir remaps it): the aligned depth stream.

METHOD
------
arm      Double integrator at qp_rate_hz. The nominal q̈ tracks the RECORDED joints (PD +
         feedforward): the motion the person reacted to.
depth    The shipped real_time_distance node, offline: every depth frame of the bag goes
         through its own _process_depth_impl (mask, ROI, DistanceEngine, LPF / hold,
         contact regime, build_cp_messages) with the REPLAYED arm at the frame's capture
         time (what its TF lookup at the stamp returns live) for the mask and the control
         points. The RECORDED arm, which is what the image shows, is erased first (its
         mask at the recorded q with the depth gate, plus every point within
         --erase-margin of it): left in, it is a phantom obstacle as soon as the replayed
         arm leaves it, and the arm flees from itself. Delivered to
         the filter T_DEPTH after capture. Obstacle tracking off, as in every real run so far:
         depth rows carry no velocity with obstacle_velocity_source tracker.
tracker  The published arm states, delivered T_CAM after capture, turned into rows as
         human_distance does (fr3_complete.yaml control points at the REPLAYED q of the
         delivery, HumanArmGeometry capsules, fill_track_fields), one message per frame.
filter   The shipped cbf_safety_filter node (fr3_control.yaml + what easy_torque passes:
         obstacle_velocity_source tracker, vobs_in_hdot false, extra_distance_topics),
         its own _on_distances, _update_constraints (cbf_update_rate_hz) and _qp_tick
         (qp_rate_hz), clock driven by the replay.
truth    The measured arm keypoints (accepted by the filter, own depth), median of 3,
         interpolated across gaps up to MAX_GAP_S, as capsules: no filter, no lag, the SAME
         for every configuration. Secondary truth: the raw depth cloud of each frame
         (after the robot mask, before any LPF / hold) against the replayed control points,
         i.e. the whole body and everything else the camera sees.

Approach events are the intervals where the measured person comes within EVENT_GAP of the
RECORDED arm: configuration free, so the same events are scored in every configuration.

The person is open loop: they reacted to the recorded arm, not to the replayed one. The
comparison is between configurations, not with the lab run.

--shift-m D moves the WORLD (the person, the tracker states, the truth AND the depth
cloud) D metres horizontally toward the robot base: the people of the lab mostly kept
clear, so the barrier hardly worked. The depth cloud is moved by moving the camera's
translation in the deprojection only (the mask still uses the true pose, so the recorded
arm stays masked): the table and the scene move too, which is the price of not segmenting.

CONFIGS
-------
nominal              no perception rows (joint limits, workspace, singularity only)
depth                depth rows only (human:=false), v_obs = 0 as on the robot
depth_res            depth rows, obstacle_velocity_source residual
tracker_pos          depth + tracker rows as capsules only: no Kalman velocity, covariance or
                     frames_seen on the wire (no tracked v_obs, no latency compensation, no
                     prediction; the residual velocity of the distance stays, as on depth rows)
tracker_vel          depth + tracker rows with the Kalman velocity, latency compensation off
tracker              depth + tracker rows (velocity + latency compensation), human_prediction:=false
pred[:T[:rho[:k]]]   depth + tracker + soft prediction rows (defaults: fr3_control.yaml).
                     The prediction row starts from the hard row's FINAL barrier (latency
                     compensation included), so it looks latency_t_blind + T past the capture
                     for an approaching limb; pred:0.115 is ~0.2 s past the capture.
pred2s[:T[:rho[:k]]] as pred, two-stage (lexicographic) QP: stage 1 without the prediction rows,
                     stage 2 with them and every hard-family slack capped at stage 1's
Every pred run also solves each tick with pred rows again with and without them (fresh,
eps 1e-6) and logs how much the prediction rows raise the safety slack (cf_*).
tracker_raw          as tracker_pos, but the capsules are the RAW keypoints: the tracker's own
                     measurements (MediaPipe + depth + its plausibility checks) without the
                     Kalman filter, each held for max_state_age_s (0.30 s) after its last
                     measurement, as the tracker keeps a predicted keypoint valid
tracker_raw_fd       as tracker, on the raw keypoints, the velocity a finite difference of the
                     last two measurements (<= RAW_FD_MAX_DT apart) and its own covariance
                     (sigma_p = kf_measurement_std: P_pp = s², P_vv = 2s²/dt², P_pv = s²/dt);
                     frames_seen = consecutive measured frames. No filter anywhere.
pred_raw[:T[:rho[:k]]]  as pred, on the tracker_raw_fd states
tracker_nocov / pred_nocov    tracker / pred with zero covariance on the wire (no sigma margins):
                     the Kalman counterpart of tracker_raw_fd0 / pred_raw0
tracker_raw_fd0 / pred_raw0   the same with zero covariance on the wire: the finite-difference
                     velocity is used as it is, no sigma margin (the honest sigma_v of a finite
                     difference, ~1.3 m/s, saturates the latency compensation)
human / human_pred[:...]   tracker rows without depth (ablation)
--set key=value (repeatable) adds a cbf_safety_filter override to every configuration.

FR3 (from kuka-thales, 12/12/2026): the FR3's control points (fr3_complete.yaml), its real_time_distance and
cbf_safety_filter; --twin runs the arm through the FR3 twin (rt_torque_controller's law, libfranka's limits, the
motors' armature, the reflex; τ_ff = M q̈ + C q̇ as qddot_to_torque) instead of the double integrator (the KUKA
servo chain of --servo is not here). Tracker replays: human_kf_consistency.py replay of the FR3 bags.

USAGE (inside the container, ROS + /ros2_ws/install sourced)
-------------------------------------------------------------------------
    S=/ros2_ws/src/franka_experiments/scripts/cbf_perception_replay.py
    # 0. does the constant-velocity forecast beat "the arm stays where it is"?
    python3 $S forecast /ros2_ws/experiment_logs/replays/kf_consistency/new/*.npz
    # 1. closed-loop runs (one process per bag x config x shift)
    python3 $S run /ros2_ws/experiment_logs/replays/kf_consistency/new/*.npz \\
        --configs depth tracker pred --shift-m 0 0.15 --jobs 3 --out /ros2_ws/experiment_logs/replays/cbf_perception
    # 2. paired statistics
    python3 $S compare /ros2_ws/experiment_logs/replays/cbf_perception --pairs depth:tracker tracker:pred depth:pred
    # thesis set (19/11): the tracker ladder, the two-stage QP and the 0.2 s-from-capture horizon
    python3 $S run /ros2_ws/experiment_logs/replays/kf_consistency/new/*.npz --configs nominal depth tracker_pos \\
        tracker_vel tracker pred pred2s pred:0.115 --shift-m 0 0.15 --jobs 8 --out DIR
    python3 $S compare DIR --pairs depth:tracker_pos tracker_pos:tracker_vel \\
        tracker_vel:tracker tracker:pred depth:tracker depth:pred pred:pred2s pred/pred:0.115
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys
import time

import numpy as np

T_CAM = 0.06          # [s] capture -> /human/per_link_distances at the filter
T_DEPTH = 0.04        # [s] capture -> /cbf/per_link_distances at the filter (blind 0.085 p95
                      #     minus the 33 ms frame period minus the QP/actuation share)
MAX_GAP_S = 0.25      # [s] longest measurement gap the truth interpolates across
EVENT_GAP = 0.30      # [m] an approach: the measured person within this of the recorded arm
CF_TOL = 1e-3         # [m/s²] a slack rise above the solver's own tolerance
PERSON_R = 0.20       # [m] depth points this close to a measured arm segment are the person's
                      #     (secondary truth min_gap_depth_person; arm radius ~7 cm + keypoint error)
KP, KD = 100.0, 20.0  # nominal tracking of the recorded joints (critically damped)
NOM_ERR_MAX = 0.06    # [rad] --nominal osc: ~5 cm at the TCP (cart_err_max)
NOM_VERR_MAX = 0.30   # [rad/s] --nominal osc
HUMAN_TOPIC = '/human/per_link_distances'
HUMAN_RADII = dict(upper_arm_radius=0.075, forearm_radius=0.065, hand_radius=0.075)
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/camera/camera/aligned_depth_to_color/camera_info'
FLANGE = 'fr3_link8'
PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RAW_HOLD_S = 0.30     # [s] a raw keypoint is held this long after its last measurement
                      #     (human_params.yaml max_state_age_s: the tracker's own validity)
RAW_FD_MAX_DT = 0.10  # [s] two measurements farther apart give no finite-difference velocity
RAW_SIGMA_P = 0.03    # [m] measurement std of a raw keypoint (kf_measurement_std)


# ═════════════════════════════════════════════════════════════════════════════
#  Configurations
# ═════════════════════════════════════════════════════════════════════════════

def parse_config(name: str, extra: dict) -> dict:
    """name -> {params (cbf_safety_filter overrides), depth, human}."""
    parts = name.split(':')
    head = parts[0]
    params = dict(obstacle_velocity_source='tracker',      # easy_torque's defaults
                  enable_vobs_in_hdot=False,
                  enable_human_prediction=False)
    strip_track = two_stage = False
    source = 'kf'                          # tracker states: the Kalman filter's or the raw keypoints
    raw_cov = True                         # raw: the finite difference's own covariance on the wire
    if head in ('tracker_raw', 'tracker_raw_fd', 'pred_raw', 'tracker_raw_fd0', 'pred_raw0'):
        source = 'raw'
        raw_cov = not head.endswith('0')
        head = {'tracker_raw': 'tracker_pos', 'tracker_raw_fd': 'tracker',
                'pred_raw': 'pred', 'tracker_raw_fd0': 'tracker', 'pred_raw0': 'pred'}[head]
    elif head in ('tracker_nocov', 'pred_nocov'):
        raw_cov = False                    # the Kalman states with zero covariance: pairs with *_raw*0
        head = head[:-len('_nocov')]
    if head == 'nominal':
        depth, human = False, False
    elif head in ('depth', 'depth_res'):
        depth, human = True, False
        if head == 'depth_res':
            params['obstacle_velocity_source'] = 'residual'
    elif head in ('tracker', 'pred', 'pred2s'):
        depth, human = True, True
        two_stage = head == 'pred2s'
    elif head == 'tracker_pos':
        # capsules only: no Kalman velocity, covariance or frames_seen on the wire, so no
        # tracked v_obs, no latency compensation, no prediction (the CBF's own residual
        # velocity of the distance stays, as on the depth rows)
        depth, human, strip_track = True, True, True
        params['enable_latency_compensation'] = False
    elif head == 'tracker_vel':
        # capsules + Kalman velocity, no latency compensation
        depth, human = True, True
        params['enable_latency_compensation'] = False
    elif head in ('human', 'human_pred'):
        depth, human = False, True
    else:
        raise SystemExit(f'unknown config {name!r}')
    if head in ('pred', 'human_pred', 'pred2s'):
        params['enable_human_prediction'] = True
        for key, value in zip(('human_prediction_horizon_s', 'rho_slack_prediction',
                               'human_prediction_k_sigma'), parts[1:]):
            params[key] = float(value)
    elif len(parts) > 1:
        raise SystemExit(f'{name!r}: only pred / human_pred take values')
    params['extra_distance_topics'] = [HUMAN_TOPIC if human else '']
    params.update(extra)
    return dict(name=name, params=params, depth=depth, human=human,
                strip_track=strip_track, two_stage=two_stage, source=source, raw_cov=raw_cov)


def parse_set(items) -> dict:
    out = {}
    for item in items or []:
        key, _, value = item.partition('=')
        try:
            out[key] = json.loads(value)
        except json.JSONDecodeError:
            out[key] = value
    return out


# ═════════════════════════════════════════════════════════════════════════════
#  The recording (tracker replay .npz)
# ═════════════════════════════════════════════════════════════════════════════

class Recording:
    """A tracker replay: published states, measured truth and recorded joints."""

    def __init__(self, path, bag_dir=''):
        d = np.load(path)
        self.path = path
        self.name = os.path.splitext(os.path.basename(path))[0]
        self.t = d['t']
        self.sides = [str(s) for s in d['sides']]
        need = [f'{self.sides[0]}/pub', 'joints_t', 'R_cb']
        missing = [k for k in need if k not in d.files]
        if missing:
            raise SystemExit(f'{path}: no {missing} (replay it again with this checkout)')
        self.R_cb, self.t_cb = d['R_cb'].astype(float), d['t_cb'].astype(float)
        bag = str(d['bag'])
        self.bag = os.path.join(bag_dir, os.path.basename(bag)) if bag_dir else bag
        if not os.path.isdir(self.bag):
            # a bag renamed after the replay (20261111_141144 -> test_hard): find it by its db3
            found = glob.glob(os.path.join(os.path.dirname(self.bag), '*',
                                           os.path.basename(self.bag) + '_0.db3'))
            if found:
                self.bag = os.path.dirname(found[0])
        self.pub, self.truth_src = {}, {}
        for s in self.sides:
            vis = d[f'{s}/vis']
            self.pub[s] = dict(pub=d[f'{s}/pub'], pos=d[f'{s}/pub_pos'], vel=d[f'{s}/pub_vel'],
                               valid=d[f'{s}/pub_valid'], cov=d[f'{s}/pub_cov'],
                               seen=d[f'{s}/pub_seen'], conf=np.nan_to_num(vis.mean(axis=1)))
            ok = (d[f'{s}/measured'] & (d[f'{s}/own_depth'] > 0.0)
                  & np.isfinite(d[f'{s}/z']).all(axis=2))
            self.truth_src[s] = (d[f'{s}/z'].copy(), ok)
            meas = d[f'{s}/measured'] & np.isfinite(d[f'{s}/z']).all(axis=2)
            self.pub[s]['raw'] = self._raw_states(d[f'{s}/z'], meas)
        jt = d['joints_t']
        order = np.argsort(jt)
        self.jt, self.jq, self.jdq = jt[order], d['joints_q'][order], d['joints_dq'][order]
        self.t0 = max(self.t[0], self.jt[0])
        self.t1 = min(self.t[-1], self.jt[-1])
        self.shift = np.zeros(3)

    def _raw_states(self, z, meas):
        """The tracker without its filter, per frame: (pos, vel, valid, cov, seen) arrays.
        Position = the last measurement, held RAW_HOLD_S; velocity = finite difference of
        the last two measurements (kept while held), its covariance from RAW_SIGMA_P."""
        n = len(self.t)
        pos = np.zeros((n, 4, 3))
        vel = np.zeros((n, 4, 3))
        valid = np.zeros((n, 4), dtype=bool)
        cov = np.zeros((n, 3, 4, 3, 3))
        seen = np.zeros((n, 4), dtype=np.int64)
        s2 = RAW_SIGMA_P ** 2
        eye = np.eye(3)
        for i in range(4):
            last_t = last_z = None
            v = np.zeros(3)
            c = np.zeros((3, 3, 3))
            run = 0
            for f in range(n):
                if meas[f, i]:
                    if last_t is not None and 0.0 < self.t[f] - last_t <= RAW_FD_MAX_DT:
                        dt = self.t[f] - last_t
                        v = (z[f, i] - last_z) / dt
                        c = np.stack([s2 * eye, 2.0 * s2 / dt ** 2 * eye, s2 / dt * eye])
                        run += 1
                    else:
                        v = np.zeros(3)
                        c = np.stack([s2 * eye, np.zeros((3, 3)), np.zeros((3, 3))])
                        run = 1
                    last_t, last_z = self.t[f], z[f, i].copy()
                elif last_t is not None and self.t[f] - last_t > RAW_FD_MAX_DT:
                    run = 0
                if last_t is not None and self.t[f] - last_t <= RAW_HOLD_S:
                    pos[f, i], vel[f, i], cov[f, :, i] = last_z, v, c
                    valid[f, i] = True
                    seen[f, i] = run
        return dict(pos=pos, vel=vel, valid=valid, cov=cov, seen=seen)

    def shift_toward_robot(self, distance):
        """Move the person rigidly by `distance` [m], horizontally, toward the robot base.
        Returns the displacement vector (the depth cloud gets the same)."""
        pts = np.concatenate([self.pub[s]['pos'][self.pub[s]['valid']] for s in self.sides])
        centre = np.median(pts, axis=0)
        u = -np.array([centre[0], centre[1], 0.0])
        u /= max(np.linalg.norm(u), 1e-9)
        u *= distance
        for s in self.sides:
            self.pub[s]['pos'] = self.pub[s]['pos'] + u
            self.pub[s]['raw']['pos'] = self.pub[s]['raw']['pos'] + u
            z, ok = self.truth_src[s]
            self.truth_src[s] = (z + u, ok)
        self.shift = u
        self._ttracks = None
        return u

    def tracker_valid(self, ts, max_age=0.3):
        """Keypoints the tracker publishes as valid at ts (its last published state, if
        younger than max_age): side -> (n, 4) bool. Configuration free."""
        out = {}
        ts = np.atleast_1d(ts)
        for s in self.sides:
            p = self.pub[s]
            idx = np.flatnonzero(p['pub'])
            v = np.zeros((len(ts), 4), dtype=bool)
            if idx.size:
                j = np.searchsorted(self.t[idx], ts, side='right') - 1
                ok = j >= 0
                f = idx[np.clip(j, 0, idx.size - 1)]
                ok &= (ts - self.t[f]) <= max_age
                v[ok] = p['valid'][f[ok]]
            out[s] = v
        return out

    def joints_at(self, ts):
        ts = np.atleast_1d(ts)
        return np.stack([np.interp(ts, self.jt, self.jq[:, j]) for j in range(self.jq.shape[1])],
                        axis=1)

    def reference(self, ts):
        """Recorded q, q̇ and a smoothed q̈ at the times ts (absolute stamps)."""
        nv = self.jq.shape[1]
        q = self.joints_at(ts)
        dq = np.stack([np.interp(ts, self.jt, self.jdq[:, j]) for j in range(nv)], axis=1)
        dt = ts[1] - ts[0]
        w = max(1, int(round(0.02 / dt)))           # 20 ms box on the velocity first
        kern = np.ones(w) / w
        dq_s = np.stack([np.convolve(dq[:, j], kern, mode='same') for j in range(nv)], axis=1)
        ddq = np.gradient(dq_s, dt, axis=0)
        return q, dq, ddq

    def _truth_tracks(self):
        """(tk, zm) per side and keypoint, the median-of-3 measurements (cached; the cache
        is dropped by shift_toward_robot)."""
        if getattr(self, '_ttracks', None) is None:
            self._ttracks = {}
            for s in self.sides:
                z, ok = self.truth_src[s]
                for i in range(4):
                    idx = np.flatnonzero(ok[:, i])
                    if idx.size < 3:
                        continue
                    zk = z[idx, i]
                    # median of 3 consecutive measurements: one outlier never makes the truth
                    zm = zk.copy()
                    zm[1:-1] = np.median(np.stack([zk[:-2], zk[1:-1], zk[2:]]), axis=0)
                    self._ttracks[(s, i)] = (self.t[idx], zm)
        return self._ttracks

    def truth(self, ts):
        """Measured keypoints at ts per side: (n, 4, 3) positions and (n, 4) validity."""
        out = {}
        ts = np.atleast_1d(np.asarray(ts, dtype=float))
        tracks = self._truth_tracks()
        for s in self.sides:
            pos = np.full((len(ts), 4, 3), np.nan)
            valid = np.zeros((len(ts), 4), dtype=bool)
            for i in range(4):
                if (s, i) not in tracks:
                    continue
                tk, zm = tracks[(s, i)]
                j = np.clip(np.searchsorted(tk, ts), 1, len(tk) - 1)
                t_lo, t_hi = tk[j - 1], tk[j]
                inside = (ts >= t_lo) & (ts <= t_hi) & (t_hi - t_lo <= MAX_GAP_S)
                a = np.clip((ts - t_lo) / np.maximum(t_hi - t_lo, 1e-9), 0.0, 1.0)[:, None]
                pos[:, i] = (1 - a) * zm[j - 1] + a * zm[j]
                valid[:, i] = inside
            out[s] = (pos, valid)
        return out


# ═════════════════════════════════════════════════════════════════════════════
#  Shipped nodes, offline
# ═════════════════════════════════════════════════════════════════════════════

class _Sink:
    """Stands in for a publisher: keeps the last message, sends nothing."""

    def __init__(self):
        self.last = None

    def publish(self, msg):
        self.last = msg


class ReplayClock:
    def __init__(self, t=0.0):
        self.t = t

    def now(self):
        from rclpy.clock import ClockType
        from rclpy.time import Time
        return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)


def capsule_frames():
    """The FR3 links the control points and capsules are rigid on (fr3_complete.yaml segments)."""
    return [f'fr3_link{i}' for i in range(9)]


class FR3Plant:
    """The arm a replay commands with q̈: twin=True the FR3 behind rt_torque_controller (twin/arm.py: its law on
    q̈ and τ_ff = M q̈ + C q̇ as qddot_to_torque, libfranka's limits and one-cycle delay, the motors' armature, the
    reflex, at 1 kHz), else a double integrator. step(q̈, dt) -> (q, q̇); reflexes counts the firmware stops (each
    followed by error_recovery, the run goes on)."""

    def __init__(self, q0, qdot0=None, twin=True):
        self.q = np.asarray(q0, float).copy()
        self.qdot = np.zeros_like(self.q) if qdot0 is None else np.asarray(qdot0, float).copy()
        self.reflexes = 0
        self.plant = None
        if twin:
            import pinocchio as pin
            from franka_experiments.twin.arm import FR3Twin, arm_model
            from franka_experiments.twin.torque_law import RtTorqueLaw
            from franka_experiments.utils.kinematics import generate_urdf_from_xacro
            self.pin = pin
            self.model = arm_model(generate_urdf_from_xacro())      # gravity off, as qddot_to_torque
            self.data = self.model.createData()
            self.plant = FR3Twin(self.model, RtTorqueLaw(), q0=self.q, joint_noise=False)
            self.plant.v[:] = self.qdot
            self.plant.law.reset(self.plant.q, self.plant.v)

    def step(self, qddot, dt, t=0.0):
        qddot = np.asarray(qddot, float)
        if self.plant is None:
            self.qdot = self.qdot + qddot * dt
            self.q = self.q + self.qdot * dt
            return self.q, self.qdot
        p = self.plant
        tau_ff = self.pin.rnea(self.model, self.data, p.q, p.v, qddot)
        # cycles of ~1 ms filling exactly dt (a 300 Hz tick: 3 cycles of 1.11 ms), so the twin keeps the replay's time
        cycles = max(1, int(round(dt / 0.001)))
        p.dt = dt / cycles
        for _ in range(cycles):
            p.step(tau_ff, True, qddot, True)
        if p.reflex:
            self.reflexes += 1
            print(f'   twin reflex at t {t:.2f}: {p.reflex}', flush=True)
            p.error_recovery()
        self.q, self.qdot = p.q.copy(), p.v.copy()
        return self.q, self.qdot


def with_overrides(cls, overrides: dict):
    """cls, whose __init__ calls super().__init__(name) with no kwargs, built with ROS
    parameter overrides: a Node subclass slotted between cls and Node in the MRO."""
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    plist = [Parameter(k, value=v) for k, v in overrides.items()]

    class _Overrides(Node):
        def __init__(self, name, **kw):
            super().__init__(name, parameter_overrides=plist, **kw)

    return type(f'Offline{cls.__name__}', (cls, _Overrides), {})


def stamp_msg(t):
    from builtin_interfaces.msg import Time as TimeMsg
    sec = int(np.floor(t))
    return TimeMsg(sec=sec, nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


class Filter:
    """cbf_safety_filter itself: timers removed, publishers sunk, clock driven here."""

    def __init__(self, params, two_stage=False, cf_pred=True):
        import rclpy
        from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
        from franka_experiments.utils.cbf_state_rows import HARD_GROUPS, NV
        node = with_overrides(CBFSafetyFilter, params)()
        node.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
        for timer in list(node.timers):          # _update_constraints and _qp_tick: called here
            node.destroy_timer(timer)
        node._priority_set = True                # no SCHED_FIFO for a replay
        node._pub, node._status_pub = _Sink(), _Sink()
        self.clock = ReplayClock()
        node.get_clock = lambda: self.clock
        self.node = node
        self.P = node.P
        self.kin = node._rows._kin
        self.dt = 1.0 / self.P.qp_rate_hz
        self.qp = None                           # (G, h_qp, q̈, lb, ub) of the last solve
        self.two_stage = bool(two_stage)
        self.cf_pred = bool(cf_pred)
        self.attribute = False                   # set by tick(): person / depth counterfactual
        self.cf = None                           # (Δs_obs, Δs_hard, Δshort_obs) of this tick
        self.attr = (0.0, 0.0)                   # (|q̈ − q̈ w/o person rows|, w/o depth rows)
        self.n_2s = self.n_2s_fail = self.n_cf_fail = 0
        hard = list(HARD_GROUPS)
        solve = node._solve

        def _solve(G, h_qp, n_c, qdot):
            lb, ub = node._box_lb.copy(), node._box_ub.copy()
            pred_idx = self._group_rows(G)[0]
            self.cf = None
            if self.two_stage and pred_idx.size:
                # Two-stage (lexicographic) QP: stage 1 without the prediction rows gives
                # the smallest slack every HARD family needs; stage 2 adds the prediction
                # rows with those slacks capped at what stage 1 needed.
                keep = np.ones(G.shape[0], dtype=bool)
                keep[pred_idx] = False
                ret = solve(G[keep], h_qp[keep], n_c - pred_idx.size, qdot)
                s1 = node._diag_slack.copy()
                if node._last_level == 0:
                    ub2 = ub.copy()
                    ub2[NV + np.array(hard)] = np.maximum(s1[hard], 0.0) * 1.001 + 1e-3
                    x = self.fresh(G, h_qp, lb, ub2, eps=1e-4)
                    if x is not None:
                        node._diag_slack[:] = x[NV:]
                        ret = (x[:NV], float(x[NV:][hard].max())) + tuple(ret[2:])
                        self.n_2s += 1
                    else:
                        self.n_2s_fail += 1
            else:
                ret = solve(G, h_qp, n_c, qdot)
            self.qp = (G, h_qp, np.array(ret[0], copy=True), lb, ub)   # q̈ as the QP chose it
            if self.cf_pred and pred_idx.size:
                self.cf = self.pred_counterfactual(G, h_qp, lb, ub, pred_idx)
            if self.attribute:
                self.attr = self.attribution(G, h_qp, lb, ub, np.asarray(ret[0]))
            return ret
        node._solve = _solve

    # ── fresh, tightly converged solves of the tick's own QP (no warm start) ──
    def fresh(self, G, h_qp, lb, ub, eps=1e-6):
        import osqp
        from franka_experiments.utils.cbf_qp_assembly import build_osqp_A, build_osqp_bounds
        from franka_experiments.utils.cbf_state_rows import N_SLACK, NV
        l, u = build_osqp_bounds(G, h_qp, lb, ub)
        u = np.maximum(u, l)                     # a solver-tolerance crossing is not a conflict
        prob = osqp.OSQP()
        try:
            prob.setup(P=self.node._P_csc, q=self.node._qvec.copy(),
                       A=build_osqp_A(G, NV, N_SLACK), l=l, u=u, eps_abs=eps, eps_rel=eps,
                       max_iter=20000, polish=True, verbose=False)
        except ValueError:
            return None
        res = prob.solve()
        if res.info.status_val not in (osqp.constant('OSQP_SOLVED'),
                                       osqp.constant('OSQP_SOLVED_INACCURATE')):
            return None
        return np.array(res.x, copy=True)

    def _group_rows(self, G):
        """(prediction rows, person rows, depth rows) of G, as index arrays. Person rows:
        every obstacle-type row (barrier, prediction, retreat cap, link speed) of the human
        topic (label '1:…'); depth rows: those of real_time_distance."""
        from franka_experiments.utils.cbf_state_rows import G_CAP, G_OBS, G_PRED, G_SPD
        empty = np.zeros(0, dtype=int)
        con = self.node._con
        if G is None or con is None:
            return empty, empty, empty
        grp = np.asarray(con.group)
        if G.shape[0] < grp.size:
            return empty, empty, empty
        person, depth = [], []
        for i, (g, lbl) in enumerate(zip(grp, con.links)):
            if g not in (G_OBS, G_CAP, G_SPD, G_PRED):
                continue
            core = str(lbl)
            for p in ('pred:', 'cap:', 'spd:'):
                if core.startswith(p):
                    core = core[len(p):]
            if core.startswith('arm:'):
                continue
            (person if core[:2] == '1:' else depth).append(i)
        return (np.flatnonzero(grp == G_PRED), np.array(person, dtype=int),
                np.array(depth, dtype=int))

    def pred_counterfactual(self, G, h_qp, lb, ub, pred_idx):
        """Does a prediction row ever make a SAFETY row give way? The same tick solved with
        and without the prediction rows (fresh, eps 1e-6): increase of s_obs, of each
        family's slack, and of the largest shortfall b − a·q̈ of the obstacle rows."""
        from franka_experiments.utils.cbf_state_rows import G_OBS, HARD_GROUPS, NV
        keep = np.ones(G.shape[0], dtype=bool)
        keep[pred_idx] = False
        x1 = self.fresh(G, h_qp, lb, ub)
        x0 = self.fresh(G[keep], h_qp[keep], lb, ub)
        if x1 is None or x0 is None:
            self.n_cf_fail += 1
            return None
        hard = list(HARD_GROUPS)
        grp = np.asarray(self.node._con.group)
        obs = np.flatnonzero(grp == G_OBS)
        A, b = -G[obs, :NV], -np.asarray(h_qp)[obs]
        short1 = float(np.max(b - A @ x1[:NV], initial=0.0))
        short0 = float(np.max(b - A @ x0[:NV], initial=0.0))
        return (float(x1[NV + G_OBS] - x0[NV + G_OBS]),
                np.asarray(x1[NV:] - x0[NV:], float),     # every family's slack rise
                short1 - short0)

    def attribution(self, G, h_qp, lb, ub, qddot):
        """|q̈ − q̈ without the person rows| and |q̈ − q̈ without the depth rows|: how much of
        this tick's command the person's rows (tracker, prediction) and the depth rows move."""
        from franka_experiments.utils.cbf_state_rows import NV
        _, person, depth = self._group_rows(G)
        out = []
        if person.size or depth.size:              # both sides of the difference fresh
            x = self.fresh(G, h_qp, lb, ub, eps=1e-4)
            if x is not None:
                qddot = x[:NV]
        for idx in (person, depth):
            if not idx.size:
                out.append(0.0)
                continue
            keep = np.ones(G.shape[0], dtype=bool)
            keep[idx] = False
            x = self.fresh(G[keep], h_qp[keep], lb, ub, eps=1e-4)
            out.append(float(np.linalg.norm(qddot - x[:NV])) if x is not None else np.nan)
        return tuple(out)

    def pred_stats(self, qddot, qddot_nom):
        """The soft prediction rows at the last solve, each row  a·q̈ ≥ b − s_pred:
        (n rows, min h_pred [m], max demand [m/s²], extra over the hard row, shortfall,
        granted fraction, binding rows). demand = b − a·q̈_nom (what the row asks beyond the
        nominal), extra = b − max(b_hard, a·q̈_nom) (what it asks beyond its own hard row too),
        shortfall = b − a·q̈ (given up through the slack), granted = (a·q̈ − a·q̈_nom)/demand.
        The figures of the row with the largest demand; NaN without prediction rows."""
        from franka_experiments.utils.cbf_state_rows import G_PRED, NV
        nan = (0, np.nan, np.nan, np.nan, np.nan, np.nan, 0)
        con = self.node._con
        if self.qp is None or self.qp[0] is None or con is None:
            return nan
        G, h_qp, qddot = self.qp[:3]
        grp = np.asarray(con.group)
        if G.shape[0] < grp.size:
            return nan
        idx = np.flatnonzero(grp == G_PRED)
        if not idx.size:
            return nan
        A = -G[:grp.size, :NV]
        b = -np.asarray(h_qp[:grp.size], float)
        a_x, a_n = A @ qddot, A @ qddot_nom
        demand = b[idx] - a_n[idx]
        short = np.maximum(b[idx] - a_x[idx], 0.0)
        bind = int(np.count_nonzero(b[idx] - a_x[idx] > -1e-3))
        i = int(np.argmax(demand))
        r = idx[i]
        lbl = str(con.links[r])
        hard = [j for j in range(grp.size) if grp[j] != G_PRED and str(con.links[j]) == lbl[5:]]
        b_hard = max((b[j] for j in hard), default=-np.inf)
        extra = b[r] - max(b_hard, a_n[r])
        granted = (np.clip((a_x[r] - a_n[r]) / demand[i], 0.0, 1.0) if demand[i] > 1e-6
                   else np.nan)
        return (int(idx.size), float(np.min(con.h_bar[idx])), float(demand[i]), float(extra),
                float(short[i]), float(granted), bind)

    def deliver(self, t, msg, src):
        self.clock.t = t
        self.node._on_distances(msg, src)

    def rebuild(self, t, q, qdot):
        from franka_experiments.utils.cbf_state_rows import JointSnap
        self.clock.t = t
        self.node._js = JointSnap(np.asarray(q, float), np.asarray(qdot, float), t)
        self.node._update_constraints()

    def tick(self, t, q, qdot, qddot_nom, attribute=False):
        from franka_experiments.utils.cbf_state_rows import NV, JointSnap, NomSnap
        node = self.node
        self.clock.t = t
        node._js = JointSnap(np.asarray(q, float), np.asarray(qdot, float), t)
        node._js_frozen_since = None
        node._nom = NomSnap(np.asarray(qddot_nom, float), t)
        node._diag_slack[:] = 0.0
        self.qp = None
        self.cf = None
        self.attr = (0.0, 0.0)
        self.attribute = attribute
        node._qp_tick()
        self.attribute = False
        return (np.array(node._qddot_prev[:NV], copy=True),
                np.array(node._diag_slack, copy=True))

    @property
    def slew_bite(self):
        """Joints whose q̈ step this tick sat on the slew box (max_qddot_delta)."""
        return int(np.count_nonzero(self.node._diag_slew_bite))

    @property
    def levels(self):
        return list(self.node._fallback_count)

    def destroy(self):
        self.node.destroy_node()


class Kin:
    """Forward kinematics of the replay (its own pinocchio data, the filter's model)."""

    def __init__(self, model, links):
        from franka_experiments.utils.kinematics import CBFKinematics
        self.kin = CBFKinematics(model)
        self.fids = {}
        for n in links:
            fid = self.kin.resolve_frame_id(n)
            if fid is not None:
                self.fids[n] = fid
        self.nv = model.nv

    def transforms(self, q):
        self.kin.update(np.asarray(q, float), np.zeros(self.nv), with_jdot=False)
        d = self.kin.data
        return {n: (d.oMf[f].rotation.copy(), d.oMf[f].translation.copy())
                for n, f in self.fids.items()}


class HumanRows:
    """human_distance, offline: the rows it publishes for one tracker frame."""

    def __init__(self, sides):
        from franka_experiments.utils.capsule_geometry import HumanArmGeometry, RobotGeometry
        from franka_experiments.utils.config import load_config_file
        cfg = load_config_file(os.path.join(PKG, 'config', 'fr3_complete.yaml'))
        self.robot_cfg, self.dist_cfg = cfg['robot'], cfg['distance']
        self.geom = RobotGeometry(definitions=[])
        self.human = HumanArmGeometry(**HUMAN_RADII)
        self.sides = sides

    def control_points(self, transforms):
        from franka_experiments.utils.human_utils import define_control_points
        return define_control_points(transforms, self.robot_cfg, self.dist_cfg)

    def truth_capsules(self, truth, j):
        return [cap for s in self.sides
                for cap in self.human.build_capsules(truth[s][0][j], valid=truth[s][1][j])]

    def capsules(self, states):
        """states: side -> (pos, vel, valid, cov, seen) or None. As distance_loop."""
        caps = []
        for side_index, side in enumerate(self.sides):
            st = states.get(side)
            if st is None or not np.any(st[2]):
                continue
            pos, vel, valid, cov, seen = st
            prefix = f'{side}_' if len(self.sides) > 1 else ''
            for cap in self.human.build_capsules(pos, valid=valid):
                cap['name'] = f"{prefix}{cap['name']}"
                cap['track_id'] = 1 + 3 * side_index + cap['indices'][0]
                cap['velocities'] = vel
                cap['covariances'] = tuple(cov)
                cap['frames_seen'] = seen
                caps.append(cap)
        return caps

    def message(self, stamp, cps, caps, confidence, strip_track=False):
        from franka_msgs.msg import LinkDistance, MultiLinkDistance
        from std_msgs.msg import Header
        from franka_experiments.utils.human_utils import fill_track_fields
        msg = MultiLinkDistance(header=Header(stamp=stamp_msg(stamp), frame_id='fr3_link0'))
        if not caps:
            return msg                       # as distance_loop: empty frame, still published
        for cp in cps:
            info = self.geom.minimum_distance_to_human([cp], caps)
            ld = LinkDistance()
            ld.robot_link_name = cp['source_capsule']
            ld.human_capsule = str(info['human_capsule'])
            ld.distance = max(0.0, float(info['distance']))
            if not strip_track:          # tracker_pos: no velocity / covariance / evidence
                fill_track_fields(ld, info['capsule'], info['alpha'])
            pr, ph = info['robot_position'], info['closest_human_point']
            n = pr - ph
            n = n / max(np.linalg.norm(n), 1e-9)
            (ld.closest_point_robot.x, ld.closest_point_robot.y,
             ld.closest_point_robot.z) = map(float, pr)
            (ld.closest_point_human.x, ld.closest_point_human.y,
             ld.closest_point_human.z) = map(float, ph)
            ld.direction.x, ld.direction.y, ld.direction.z = map(float, n)
            ld.valid = True
            ld.confidence = float(confidence)
            msg.links.append(ld)
        return msg

    def gap(self, cps, caps):
        """Smallest signed surface gap between the control points and the capsules."""
        if not caps:
            return np.inf
        return float(self.geom.minimum_distance_to_human(cps, caps)['distance'])


class Depth:
    """real_time_distance itself, fed the bag's depth frames one by one."""

    def __init__(self, rec, scratch, erase_margin=0.04):
        import rclpy
        from scipy.spatial.transform import Rotation
        import franka_experiments.nodes.real_time_distance as rtd_mod
        # The extrinsics the tracker replay used (those of the recording), as a yaml
        qx, qy, qz, qw = Rotation.from_matrix(rec.R_cb).as_quat()
        ext = os.path.join(scratch, f'extrinsics_{rec.name}_{os.getpid()}.yaml')
        with open(ext, 'w') as f:
            f.write(f'translation: {{x: {rec.t_cb[0]!r}, y: {rec.t_cb[1]!r}, z: {rec.t_cb[2]!r}}}\n'
                    f'rotation: {{x: {qx!r}, y: {qy!r}, z: {qz!r}, w: {qw!r}}}\n')
        # The node samples each link mesh for the robot mask with trimesh's sample() and no
        # seed: every instance would get its own mask (a pixel here and there), so two runs
        # of the same configuration would differ and every pair of configurations would
        # differ by mask noise too. Seeded here, for the replay only.
        import trimesh
        sample = trimesh.Trimesh.sample

        def _seeded(mesh, count, *a, seed=None, **kw):
            return sample(mesh, count, *a, seed=0 if seed is None else seed, **kw)
        trimesh.Trimesh.sample = _seeded
        try:
            node = with_overrides(rtd_mod.RealTimeDistance, {
                'robot_config_path': os.path.join(PKG, 'config', 'fr3_complete.yaml'),
                'camera_extrinsics_path': ext,
                'visualize': False, 'publish_overlay_image': False})()
        finally:
            trimesh.Trimesh.sample = sample
        node.get_logger().set_level(rclpy.logging.LoggingSeverity.ERROR)
        node.multi_dist_pub, node.dist_pub, node.per_link_dist_pub = _Sink(), _Sink(), _Sink()
        node._cal_enabled = False
        node.distance_engine._export_cloud = True        # the secondary truth reads it
        # The scene moves with the person (deprojection only; the mask keeps the true pose)
        node.t_base_f32 = (node.t_base + rec.shift).astype(np.float32)
        self.t_scene = node.t_base + rec.shift
        self.R_base = node.R_base

        class _TF:
            last_pose_age_s = 0.0
            last_levels = [0, 0, 0]
            transforms = None

            def lookup_all(self, names, stamp):
                return self.transforms
        node.tf_mgr = _TF()      # its "TF at the stamp": the replayed arm (process())
        self.node = node
        self.reader = None
        self.rec = rec
        self._last_stamp = None
        self.erase_margin = float(erase_margin)
        self.erased_px = 0

    def frames(self, t_from):
        """(stamp, cv depth image, msg) of the bag's depth stream from t_from on."""
        from rclpy.serialization import deserialize_message
        from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
        from sensor_msgs.msg import CameraInfo, Image
        reader = SequentialReader()
        reader.open(StorageOptions(uri=self.rec.bag, storage_id='sqlite3'),
                    ConverterOptions(input_serialization_format='cdr',
                                     output_serialization_format='cdr'))
        reader.set_filter(StorageFilter(topics=[DEPTH_TOPIC, INFO_TOPIC]))
        try:
            reader.seek(int((t_from - 2.0) * 1e9))
        except Exception:
            pass
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic == INFO_TOPIC:
                if self.node.fx is None:
                    self.node.camera_info_callback(deserialize_message(data, CameraInfo))
                continue
            msg = deserialize_message(data, Image)
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if st < t_from or st == self._last_stamp or self.node.fx is None:
                continue
            self._last_stamp = st
            yield st, self.node.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough'), msg

    def erase_recorded_arm(self, img, tr_recorded, cps_recorded):
        """The bag's image shows the RECORDED arm. Once the replayed arm leaves it, its
        pixels (and whatever leaks past the mask) are a phantom obstacle the replayed arm
        flees from, a positive feedback seen in the first test (43 cm off the reference).
        So the recorded arm is erased (depth 0 = invalid) before the node sees the frame:
          1. the node's own exclusion at the recorded pose (mask, dilation, depth gate:
             what stands in front of the arm is kept);
          2. every point within erase_margin of a control-point sphere of the recorded arm
             (calibration leaks the 2D mask misses).
        The node then masks the REPLAYED arm, as live. Cost: what the recorded arm hid or
        stood next to is invisible too."""
        mb = self.node.mask_builder
        mb.rebuild(tr_recorded, img.shape)
        depth_m = img.astype(np.float32) * np.float32(0.001)
        erase = mb.search_exclusion_mask.copy()
        eng = self.node.distance_engine
        if mb.robot_depth is not None and eng._depth_gate_tol > 0.0:
            z_rob = mb.robot_depth - eng._depth_gate_bias
            erase &= ~((depth_m > 0) & (depth_m < z_rob - eng._depth_gate_tol))
        if self.erase_margin > 0.0 and cps_recorded:
            centres = np.array([cp['position'] for cp in cps_recorded])
            reach = np.array([cp['radius'] for cp in cps_recorded]) + self.erase_margin
            v, u = np.nonzero(depth_m > 0)
            z = depth_m[v, u].astype(np.float64)
            node = self.node
            pc = np.stack([(u - node.cx) * z / node.fx, (v - node.cy) * z / node.fy, z], axis=1)
            pb = pc @ self.R_base.T + node.t_base
            # cheap pre-filter: only points inside the arm's bounding box (+ reach)
            lo, hi = centres.min(0) - reach.max(), centres.max(0) + reach.max()
            box = np.all((pb >= lo) & (pb <= hi), axis=1)
            if box.any():
                from scipy.spatial import cKDTree
                pbb = pb[box]
                near = np.zeros(len(pbb), bool)
                tree = cKDTree(pbb)
                for c, rr in zip(centres, reach):
                    idx = tree.query_ball_point(c, rr)
                    if idx:
                        near[idx] = True
                bi = np.flatnonzero(box)[near]
                erase[v[bi], u[bi]] = True
        out = img.copy()
        out[erase] = 0
        self.erased_px = int(erase.sum())
        return out

    def process(self, img, msg, tr_recorded, tr_replayed, cps_recorded, cps_replayed,
                person_segs=None):
        """One frame: the published MultiLinkDistance (or None), the raw cloud gap and the
        raw cloud gap of the person alone (the points within PERSON_R of a measured arm
        segment; inf without a measured segment)."""
        node = self.node
        img = self.erase_recorded_arm(img, tr_recorded, cps_recorded)
        node.tf_mgr.transforms = tr_replayed   # mask AND control points at the REPLAYED arm
        node.per_link_dist_pub.last = None
        node.distance_engine.last_obstacle_cloud = None
        try:
            node._process_depth_impl((img, msg))
        except Exception as exc:                 # as _compute_loop: the frame is lost
            print(f'   depth frame lost: {exc!r}', flush=True)
            return None, np.inf, np.inf
        cloud = node.distance_engine.last_obstacle_cloud
        gap = gap_p = np.inf
        if cloud is not None and len(cloud.p_cam):
            from scipy.spatial import cKDTree
            pts = cloud.p_cam.astype(np.float64) @ self.R_base.T + self.t_scene
            tree = cKDTree(pts)
            centres = np.array([cp['position'] for cp in cps_replayed])
            radii = np.array([cp['radius'] for cp in cps_replayed])
            dist, _ = tree.query(centres)
            gap = float(np.min(dist - radii))
            if person_segs:
                near = np.zeros(len(pts), dtype=bool)
                for a, b in person_segs:
                    ab = b - a
                    tt = np.clip(((pts - a) @ ab) / max(float(ab @ ab), 1e-12), 0.0, 1.0)
                    near |= np.linalg.norm(pts - (a + tt[:, None] * ab), axis=1) < PERSON_R
                if near.any():
                    tp = cKDTree(pts[near])
                    dist_p, _ = tp.query(centres)
                    gap_p = float(np.min(dist_p - radii))
        return node.per_link_dist_pub.last, gap, gap_p


# ═════════════════════════════════════════════════════════════════════════════
#  One closed-loop run
# ═════════════════════════════════════════════════════════════════════════════

def run_job(job):
    """One bag x configuration x shift, in its own process (own ROS domain)."""
    os.environ['ROS_DOMAIN_ID'] = str(job['domain'])
    if not os.environ.get('CYCLONEDDS_URI'):   # docker/cyclonedds.xml keeps DDS on lo; LOCALHOST_ONLY on top fails
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
    import rclpy
    from franka_experiments.utils.cbf_state_rows import GROUP_NAMES, N_SLACK
    wall0 = time.monotonic()
    rclpy.init()
    rec = Recording(job['npz'], job['bag_dir'])
    if job['shift']:
        rec.shift_toward_robot(job['shift'])
    cfg = parse_config(job['config'], job['set'])
    F = Filter(cfg['params'], two_stage=cfg['two_stage'], cf_pred=not cfg['two_stage'])
    P = F.P
    hr = HumanRows(rec.sides)
    links = list(dict.fromkeys(list(hr.robot_cfg['segment_links']) + list(capsule_frames())))
    kin = Kin(F.kin.model, links)
    depth = Depth(rec, job['scratch'], job['erase_margin']) if cfg['depth'] else None
    t_cam, t_depth = job['t_cam'], job['t_depth']

    dt = F.dt
    every = max(1, int(round(P.qp_rate_hz / P.cbf_update_rate_hz)))
    t0 = rec.t0 + job['start']
    t1 = rec.t1 if not job['duration'] else min(rec.t1, t0 + job['duration'])
    n = int((t1 - t0) / dt)
    ts = t0 + np.arange(n) * dt
    q_ref, dq_ref, ddq_ref = rec.reference(ts)
    if job.get('ref_lp'):
        # 10/12/2026 --ref-lp HZ: the recorded arm already carries the lab CBF's own dodges and contact chatter,
        # and a nominal that tracks it feeds that chatter back in; zero-phase low-pass (4th order) of q_ref
        # keeps the task and the slow part of the dodges only
        from scipy.signal import butter, filtfilt
        bb, aa = butter(4, float(job['ref_lp']) / (0.5 / (ts[1] - ts[0])))
        q_ref = filtfilt(bb, aa, q_ref, axis=0)
        dq_ref = np.gradient(q_ref, ts[1] - ts[0], axis=0)
        ddq_ref = np.gradient(dq_ref, ts[1] - ts[0], axis=0)
    tb = ts[::every]
    truth = rec.truth(tb)
    q_hist = np.zeros((n + 1, q_ref.shape[1]))

    def q_at(stamp, k):
        """Replayed q at a past stamp (k = current tick)."""
        i = int(round((stamp - t0) / dt))
        return q_hist[min(max(i, 0), k)]

    # perception queues
    h_frames = [f for f in range(len(rec.t)) if rec.t[f] + t_cam >= t0]
    h_ptr = 0
    latest = {s: None for s in rec.sides}
    latest_conf = {s: 0.0 for s in rec.sides}
    if depth is not None:
        d_iter = depth.frames(t0 - t_depth)
    else:                                         # heartbeat at 30 Hz: no rows, not blind
        d_iter = ((s, None, None) for s in np.arange(t0 - t_depth, t1 + 1.0, 1.0 / 30.0))
    d_next = next(d_iter, None)

    q, qdot = q_ref[0].copy(), dq_ref[0].copy()
    q_hist[0] = q
    # The arm: the FR3 twin with --twin (FR3Plant), else the double integrator
    plant = FR3Plant(q, qdot, twin=bool(job.get('twin')))
    rev_sign = np.zeros(q.size)
    rev_acc = 0
    fl = kin.fids[FLANGE]
    nb = len(tb)
    out = dict(t=tb, gap=np.full(nb, np.inf), gap_ref=np.full(nb, np.inf),
               gap_ref_prev=np.full(nb, np.inf), dev=np.zeros(nb), corr=np.zeros(nb),
               corr_peak=np.zeros(nb), qdd=np.zeros((nb, q.size)), nom=np.zeros((nb, q.size)),
               slack=np.zeros((nb, N_SLACK)), d_depth=np.full(nb, np.inf),
               d_human=np.full(nb, np.inf),
               pred_n=np.zeros(nb), pred_hmin=np.full(nb, np.nan),
               pred_demand=np.full(nb, np.nan), pred_extra=np.full(nb, np.nan),
               pred_short=np.full(nb, np.nan), pred_granted=np.full(nb, np.nan),
               pred_bind=np.zeros(nb), pred_shift=np.zeros(nb),
               hlat=np.zeros(nb), pred_rho=np.full(nb, np.nan),
               # prediction counterfactual, per scoring window: ticks with prediction rows,
               # ticks where they raised s_obs by more than CF_TOL, largest rises
               cf_n=np.zeros(nb), cf_up=np.zeros(nb), cf_obs=np.zeros(nb),
               cf_fam=np.zeros((nb, N_SLACK)), cf_short=np.zeros(nb),
               # |q̈ − q̈ without the person rows| / without the depth rows (50 Hz)
               corr_person=np.zeros(nb), corr_depthrows=np.zeros(nb),
               slew_ticks=np.zeros(nb),                 # ticks with a joint on the slew box
               rev=np.zeros(nb),                        # joint-velocity reversals (|q̇| > 0.02 rad/s on both sides)
               truth_mask=np.zeros((nb, len(rec.sides)), dtype=np.uint8),
               track_mask=np.zeros((nb, len(rec.sides)), dtype=np.uint8))
    for si, s in enumerate(rec.sides):                  # configuration free
        bits = 1 << np.arange(4)
        out['truth_mask'][:, si] = (truth[s][1] * bits).sum(axis=1)
        out['track_mask'][:, si] = (rec.tracker_valid(tb)[s] * bits).sum(axis=1)
    jerk_tick = np.zeros(n, dtype=np.float32)            # |Δq̈|/dt at the QP rate
    qdd_prev = None
    cf_acc = np.zeros(4)
    cf_fam = np.zeros(N_SLACK)
    slew_acc = 0
    depth_t, depth_gap, depth_gap_p, erased = [], [], [], []
    last_d = {'depth': np.inf, 'human': np.inf}
    corr_peak, slack_peak = 0.0, np.zeros(N_SLACK)
    prev_caps = []
    n_depth = n_human = 0

    def msg_min(msg):
        return min((ld.distance for ld in msg.links if ld.valid), default=np.inf)

    for k, t in enumerate(ts):
        # ── perception, in order of arrival at the filter
        while True:
            due_h = rec.t[h_frames[h_ptr]] + t_cam if h_ptr < len(h_frames) else np.inf
            due_d = d_next[0] + t_depth if d_next is not None else np.inf
            if not cfg['human']:
                due_h = np.inf
            if min(due_h, due_d) > t:
                break
            if due_d <= due_h:
                st, img, msg = d_next
                if depth is not None:
                    tr_rec = kin.transforms(rec.joints_at(st)[0])
                    tr_rep = kin.transforms(q_at(st, k))
                    cps = hr.control_points(tr_rep)
                    tru = rec.truth([st])
                    segs = [(tru[s][0][0, i], tru[s][0][0, i + 1]) for s in rec.sides
                            for i in range(3) if tru[s][1][0, i] and tru[s][1][0, i + 1]]
                    dmsg, g, gp = depth.process(img, msg, tr_rec, tr_rep,
                                                hr.control_points(tr_rec), cps, segs)
                    erased.append(depth.erased_px)
                    depth_t.append(st)
                    depth_gap.append(g)
                    depth_gap_p.append(gp)
                    n_depth += 1
                else:
                    from franka_msgs.msg import MultiLinkDistance
                    from std_msgs.msg import Header
                    dmsg = MultiLinkDistance(header=Header(stamp=stamp_msg(st),
                                                           frame_id='fr3_link0'))
                if dmsg is not None:
                    F.deliver(t, dmsg, 0)
                    last_d['depth'] = msg_min(dmsg)
                d_next = next(d_iter, None)
            else:
                f = h_frames[h_ptr]
                h_ptr += 1
                for s in rec.sides:
                    p = rec.pub[s]
                    if p['pub'][f]:
                        src = p['raw'] if cfg['source'] == 'raw' else p
                        cov = src['cov'][f] if cfg['raw_cov'] else np.zeros_like(src['cov'][f])
                        latest[s] = (src['pos'][f], src['vel'][f], src['valid'][f],
                                     cov, src['seen'][f])
                        latest_conf[s] = p['conf'][f]
                caps = hr.capsules(latest)
                valid_sides = [s for s in rec.sides
                               if latest[s] is not None and np.any(latest[s][2])]
                conf = np.mean([latest_conf[s] for s in valid_sides]) if valid_sides else 0.0
                cps = hr.control_points(kin.transforms(q_at(t, k)))
                hmsg = hr.message(rec.t[f], cps, caps, conf, strip_track=cfg['strip_track'])
                F.deliver(t, hmsg, 1)
                last_d['human'] = msg_min(hmsg)
                n_human += 1

        qc, qdc = q, qdot
        if k % every == 0:
            j = k // every
            # the recorded arm against the measured person: the configuration-free events
            tr_ref = kin.transforms(q_ref[k])
            cps_ref = hr.control_points(tr_ref)
            flange_ref = tr_ref[FLANGE][1]
            true_caps = hr.truth_capsules(truth, j)
            out['gap_ref'][j] = hr.gap(cps_ref, true_caps)
            # previous truth against the CURRENT recorded arm: the person's own closing speed
            out['gap_ref_prev'][j] = hr.gap(cps_ref, prev_caps)
            prev_caps = true_caps
            tr = kin.transforms(q)
            out['gap'][j] = hr.gap(hr.control_points(tr), true_caps)
            out['dev'][j] = float(np.linalg.norm(tr[FLANGE][1] - flange_ref))
            out['d_depth'][j], out['d_human'][j] = last_d['depth'], last_d['human']
            F.rebuild(t, qc, qdc)
        if job.get('nominal') == 'osc':
            # 9/12/2026: bounded like the OSC commanders (kp/kd 40/12, error capped as cart_err_max caps it):
            # the unbounded PD pulled harder the further a dodge took the arm, a fight no real commander has
            qddot_nom = (ddq_ref[k] + 40.0 * np.clip(q_ref[k] - qc, -NOM_ERR_MAX, NOM_ERR_MAX)
                         + 12.0 * np.clip(dq_ref[k] - qdc, -NOM_VERR_MAX, NOM_VERR_MAX))
        else:
            qddot_nom = ddq_ref[k] + KP * (q_ref[k] - qc) + KD * (dq_ref[k] - qdc)
        qddot, slack = F.tick(t, qc, qdc, qddot_nom, attribute=(k % every == 0))
        if qdd_prev is not None:
            jerk_tick[k] = np.linalg.norm(qddot - qdd_prev) / dt
        qdd_prev = qddot
        slew_acc += F.slew_bite > 0
        if F.cf is not None:
            d_obs, d_fam, d_short = F.cf
            cf_acc[0] += 1
            cf_acc[1] += d_obs > CF_TOL
            cf_acc[2:] = np.maximum(cf_acc[2:], (d_obs, d_short))
            cf_fam = np.maximum(cf_fam, d_fam)
        c = float(np.linalg.norm(qddot - qddot_nom))
        corr_peak = max(corr_peak, c)
        slack_peak = np.maximum(slack_peak, slack[:N_SLACK])
        if k % every == 0:
            j = k // every
            out['qdd'][j], out['nom'][j], out['corr'][j] = qddot, qddot_nom, c
            (out['pred_n'][j], out['pred_hmin'][j], out['pred_demand'][j],
             out['pred_extra'][j], out['pred_short'][j], out['pred_granted'][j],
             out['pred_bind'][j]) = F.pred_stats(qddot, qddot_nom)
            out['pred_shift'][j] = float(getattr(F.node._rows, 'diag_hpred', 0.0))
            out['hlat'][j] = float(getattr(F.node._rows, 'diag_hlat', 0.0))
            out['pred_rho'][j] = float(getattr(F.node._rows, 'diag_pred_rho', np.nan))
            out['corr_person'][j], out['corr_depthrows'][j] = F.attr
        if (k + 1) % every == 0 or k == n - 1:
            j = k // every
            out['corr_peak'][j], out['slack'][j] = corr_peak, slack_peak
            corr_peak, slack_peak = 0.0, np.zeros(N_SLACK)
            out['cf_n'][j], out['cf_up'][j], out['cf_obs'][j], out['cf_short'][j] = cf_acc
            out['cf_fam'][j] = cf_fam
            out['slew_ticks'][j] = slew_acc
            out['rev'][j] = rev_acc
            cf_acc[:], cf_fam, slew_acc, rev_acc = 0.0, np.zeros(N_SLACK), 0, 0
        q, qdot = plant.step(qddot, dt, t - t0)
        sgn = np.where(qdot > 0.02, 1.0, np.where(qdot < -0.02, -1.0, 0.0))
        flip = (sgn != 0) & (rev_sign != 0) & (sgn != rev_sign)
        rev_acc += int(flip.sum())
        rev_sign = np.where(sgn != 0, sgn, rev_sign)
        q_hist[k + 1] = q

    meta = dict(bag=rec.name, config=cfg['name'], params=cfg['params'], shift=job['shift'],
                shift_vec=rec.shift.tolist(), t_cam=t_cam, t_depth=t_depth,
                d_safe=float(P.d_safe), dt_score=dt * every, erase_margin=job['erase_margin'],
                erased_px_mean=float(np.mean(erased)) if erased else 0.0, levels=[int(x) for x in F.levels],
                groups=list(GROUP_NAMES), n_depth=n_depth, n_human=n_human,
                sides=list(rec.sides), every=every, strip_track=cfg['strip_track'],
                source=cfg['source'], raw_cov=cfg['raw_cov'],
                two_stage=cfg['two_stage'], n_2s=F.n_2s, n_2s_fail=F.n_2s_fail,
                n_cf_fail=F.n_cf_fail, git=job.get('git', ''), twin=bool(job.get('twin')),
                twin_reflexes=int(plant.reflexes), ref_lp=float(job.get('ref_lp') or 0.0), nominal=job.get('nominal', 'pd'),
                wall_s=time.monotonic() - wall0, npz=os.path.abspath(job['npz']))
    np.savez_compressed(job['out'], meta=json.dumps(meta), depth_t=np.array(depth_t),
                        depth_gap=np.array(depth_gap), depth_gap_person=np.array(depth_gap_p),
                        jerk_tick=jerk_tick, **out)
    F.destroy()
    if depth is not None:
        depth.node.destroy_node()
    rclpy.shutdown()
    return job['out'], meta['wall_s']


def cmd_run(args):
    import multiprocessing as mp
    extra = parse_set(args.set)
    for c in args.configs:
        parse_config(c, extra)                   # fail early on a typo
    os.makedirs(args.out, exist_ok=True)
    scratch = os.path.join(args.out, '.tmp')
    os.makedirs(scratch, exist_ok=True)
    try:
        import subprocess
        git = subprocess.run(['git', '-C', PKG, 'rev-parse', '--short', 'HEAD'],
                             capture_output=True, text=True).stdout.strip()
        dirty = subprocess.run(['git', '-C', PKG, 'status', '--porcelain', '--', '.'],
                               capture_output=True, text=True).stdout.strip()
        git = git + ('+dirty' if dirty else '')
    except Exception:
        git = ''
    jobs = []
    for path in args.replays:
        name = os.path.splitext(os.path.basename(path))[0]
        for shift in args.shift_m:
            for c in args.configs:
                tag = f"{name}__s{int(round(100 * shift)):02d}__{c.replace(':', '-')}"
                out = os.path.join(args.out, tag + '.npz')
                if os.path.exists(out) and not args.force:
                    print(f'   exists, skipped: {out}')
                    continue
                jobs.append(dict(npz=path, bag_dir=args.bag_dir, config=c, shift=shift,
                                 set=extra, t_cam=args.t_cam, t_depth=args.t_depth,
                                 start=args.start_s, duration=args.duration_s, out=out,
                                 scratch=scratch, domain=0, erase_margin=args.erase_margin,
                                 git=git, twin=args.twin, nominal=args.nominal,
                                 ref_lp=args.ref_lp))
    for i, job in enumerate(jobs):
        job['domain'] = args.domain_base + i % max(args.jobs, 1)
    print(f'{len(jobs)} runs, {args.jobs} at a time -> {args.out}', flush=True)
    if args.jobs <= 1:
        for job in jobs:
            out, wall = run_job(job)
            print(f'   done {os.path.basename(out)} ({wall:.0f} s)', flush=True)
        return
    ctx = mp.get_context('spawn')
    with ctx.Pool(args.jobs, maxtasksperchild=1) as pool:
        for out, wall in pool.imap_unordered(run_job, jobs):
            print(f'   done {os.path.basename(out)} ({wall:.0f} s)', flush=True)


# ═════════════════════════════════════════════════════════════════════════════
#  Scoring
# ═════════════════════════════════════════════════════════════════════════════

HIGHER_BETTER = {'min_gap': True, 'min_gap_depth': True, 'min_gap_depth_person': True,
                 'lead': True, 'gap_onset': True, 'lead_sep': True,
                 't_in': False, 'depth_t': False, 'corr_peak': False, 'corr_int': False,
                 'jerk_p50': False, 'jerk_p95': False, 'dev_max': False, 'slew_frac': False}
TOL = {'min_gap': 0.005, 'min_gap_depth': 0.005, 'min_gap_depth_person': 0.005,
       'lead': 0.02, 'gap_onset': 0.005, 'lead_sep': 0.02,
       't_in': 0.02, 'depth_t': 0.0005, 'corr_peak': 0.5, 'corr_int': 0.1,
       'jerk_p50': 5.0, 'jerk_p95': 20.0, 'dev_max': 0.005, 'slew_frac': 0.01}
UNITS = {'min_gap': ('cm', 100), 'min_gap_depth': ('cm', 100),
         'min_gap_depth_person': ('cm', 100), 'lead': ('ms', 1000),
         'lead_sep': ('ms', 1000),
         'gap_onset': ('cm', 100), 't_in': ('ms', 1000), 'depth_t': ('mm·s', 1000),
         'corr_peak': ('rad/s²', 1), 'corr_int': ('rad/s', 1), 'jerk_p50': ('rad/s³', 1),
         'jerk_p95': ('rad/s³', 1), 'dev_max': ('cm', 100), 'slew_frac': ('%', 100)}


def events(gap_ref, dt, threshold=EVENT_GAP):
    """[start, end) index pairs where the measured person is within threshold of the
    recorded arm, merged across dips shorter than 0.3 s."""
    close = np.isfinite(gap_ref) & (gap_ref < threshold)
    idx = np.flatnonzero(np.diff(np.concatenate([[0], close.astype(int), [0]])))
    merged = []
    for a, b in zip(idx[::2], idx[1::2]):
        if merged and (a - merged[-1][1]) * dt < 0.3:
            merged[-1] = (merged[-1][0], b)
        else:
            merged.append((a, b))
    return merged


def closing_speed(r):
    """[m/s] the person's own closing speed on the recorded arm (arm frozen per sample),
    median of 5: positive = approaching."""
    v = (r['gap_ref_prev'] - r['gap_ref']) / r['dt_score']
    v[~np.isfinite(v)] = 0.0
    pad = np.pad(v, 2, mode='edge')
    return np.median(np.stack([pad[i:i + len(v)] for i in range(5)]), axis=0)


def truth_state(r):
    """Per scoring sample, configuration free: (ok, present, missing).
    missing  the tracker publishes a keypoint the truth does not have (the truth would
             count a limb the CBF sees as absent, i.e. as safe);
    present  the truth has at least one keypoint;
    ok       not missing (a sample where nobody is seen by either is ok: nobody there).
    Runs made before the masks were logged: everything ok."""
    if 'truth_mask' not in r:
        n = len(r['gap'])
        return np.ones(n, bool), np.isfinite(r['gap']), np.zeros(n, bool)
    tm, km = r['truth_mask'].astype(int), r['track_mask'].astype(int)
    missing = np.any(km & ~tm & 0xF, axis=1)
    present = np.any(tm != 0, axis=1)
    return ~missing, present, missing


def event_metrics(r, ev, a_cfg):
    dt, d_safe = r['dt_score'], r['d_safe']
    t, gap, corr = r['t'], r['gap'], r['corr_peak']
    pre, post = int(round(a_cfg.pre_s / dt)), int(round(0.5 / dt))
    n = len(gap)
    vh = closing_speed(r)
    ok, _, _ = truth_state(r)
    every = int(r.get('every', 6))
    jt = r.get('jerk_tick')
    rows = []
    for a, b in ev:
        w0, w1 = max(0, a - pre), min(n, b + post)
        s0, s1 = a, min(n, b + post)
        g = np.where(np.isfinite(gap[s0:s1]), gap[s0:s1], np.inf)
        gr = r['gap_ref'][a:b]
        anchor = a + int(np.argmin(np.where(np.isfinite(gr), gr, np.inf)))
        inside = g < d_safe
        # onset: first super-threshold correction from pre_s before the event to the anchor
        c = corr[w0:anchor + 1]
        hit = np.flatnonzero(c > a_cfg.theta)
        if hit.size:
            onset = w0 + int(hit[0])
            lead = (anchor - onset) * dt
            g_on = gap[onset] if np.isfinite(gap[onset]) else np.nan
        else:
            lead, g_on = 0.0, np.nan
        # separation onset: first time the replayed arm is a_cfg.sep FARTHER from the
        # measured person than the recorded arm (the reaction TO THE PERSON; the activity
        # onset above also fires on joint limits, workspace, the table seen by the depth)
        sep = r['gap'][w0:anchor + 1] - r['gap_ref'][w0:anchor + 1]
        hs = np.flatnonzero(np.isfinite(sep) & (sep > a_cfg.sep))
        lead_sep = (anchor - (w0 + int(hs[0]))) * dt if hs.size else 0.0
        # jerk at the QP rate (|Δq̈| between consecutive ticks / dt), over the window
        if jt is not None and len(jt):
            jw = jt[w0 * every:w1 * every]
        else:                                   # older runs: q̈ sampled at the scoring rate
            qdd = r['qdd'][w0:w1]
            jw = np.linalg.norm(np.diff(qdd, axis=0), axis=1) / dt if len(qdd) > 1 else [0.0]
        dm = (r['depth_t'] >= t[s0]) & (r['depth_t'] <= t[s1 - 1])
        dgp = r.get('depth_gap_person')
        slew = (float(np.sum(r['slew_ticks'][w0:w1]) / max((w1 - w0) * every, 1))
                if 'slew_ticks' in r else np.nan)
        rows.append(dict(
            t=float(t[a]), dur=float((b - a) * dt), anchor_t=float(t[anchor]),
            v_h=float(np.max(vh[max(0, a - int(round(0.5 / dt))):anchor + 1])),
            gap_ref_min=float(np.min(gr)),
            truth_cov=float(np.mean(ok[s0:s1])),
            min_gap=float(np.min(g)),
            min_gap_depth=float(np.min(r['depth_gap'][dm])) if dm.any() else np.inf,
            min_gap_depth_person=(float(np.min(dgp[dm])) if dgp is not None and dgp.size
                                  and dm.any() else np.inf),
            t_in=float(inside.sum() * dt),
            depth_t=float(np.sum(np.where(inside, d_safe - g, 0.0)) * dt),
            lead=float(lead), reacted=bool(hit.size), gap_onset=float(g_on),
            lead_sep=float(lead_sep), reacted_sep=bool(hs.size),
            corr_peak=float(np.max(corr[w0:w1])),
            corr_int=float(np.sum(corr[w0:w1]) * dt),
            jerk_p50=float(np.percentile(jw, 50)), jerk_p95=float(np.percentile(jw, 95)),
            slew_frac=slew,
            dev_max=float(np.max(r['dev'][s0:s1]))))
    return rows


def run_metrics(r, a_cfg):
    dt, d_safe = r['dt_score'], r['d_safe']
    warm = int(round(a_cfg.warmup_s / dt))       # the first ticks: the filter's start-up step
    every = int(r.get('every', 6))
    nb = len(r['gap'])
    jt = r.get('jerk_tick')
    r = {k: (v[warm:] if isinstance(v, np.ndarray) and v.ndim and len(v) == nb
             and k not in ('depth_t', 'depth_gap', 'depth_gap_person', 'jerk_tick') else v)
         for k, v in r.items()}
    gap = r['gap']
    fin = np.isfinite(gap)
    ok, present, missing = truth_state(r)
    inside = fin & (gap < d_safe)
    far = ~fin | (gap > a_cfg.far)
    vis_far = ok & present & fin & (gap > a_cfg.far)     # the person seen, and far
    if jt is not None and len(jt):
        jerk = np.asarray(jt[warm * every:], float)
    else:
        jerk = np.linalg.norm(np.diff(r['qdd'], axis=0), axis=1) / dt
    act = r['corr_peak'] > a_cfg.theta
    m = dict(
        dur_s=float(len(gap) * dt),
        min_gap=float(np.min(gap[fin])) if fin.any() else np.inf,
        t_in=float(inside.sum() * dt),
        t_in_ok=float((inside & ok).sum() * dt),
        depth_t=float(np.sum(np.where(inside, d_safe - gap, 0.0)) * dt),
        depth_t_ok=float(np.sum(np.where(inside & ok, d_safe - gap, 0.0)) * dt),
        truth_missing_s=float(missing.sum() * dt),
        truth_absent_s=float((~present).sum() * dt),
        truth_present_s=float(present.sum() * dt),
        active_s=float(np.sum(act) * dt),
        far_active_s=float(np.sum(act & far) * dt),
        far_active_vis_s=float(np.sum(act & vis_far) * dt),
        vis_far_s=float(vis_far.sum() * dt),
        dev_mean=float(np.mean(r['dev'])), dev_p95=float(np.percentile(r['dev'], 95)),
        jerk_p50=float(np.percentile(jerk, 50)), jerk_p95=float(np.percentile(jerk, 95)),
        jerk_p99=float(np.percentile(jerk, 99)),
        slack_max={g: float(r['slack'][:, i].max()) for i, g in enumerate(r['groups'])},
        s_obs_active_s=float(np.sum(r['slack'][:, list(r['groups']).index('obs')] > 1e-3) * dt),
        levels=r['levels'])
    if 'corr_person' in r:
        m['far_person_vis_s'] = float(np.sum((r['corr_person'] > a_cfg.theta) & vis_far) * dt)
        m['far_depthrows_vis_s'] = float(
            np.sum((r['corr_depthrows'] > a_cfg.theta) & vis_far) * dt)
        m['slew_frac'] = float(np.sum(r['slew_ticks']) / max(len(gap) * every, 1))
        n_cf = float(np.sum(r['cf_n']))
        m['cf'] = dict(ticks=n_cf, up=float(np.sum(r['cf_up'])),
                       up_frac=float(np.sum(r['cf_up']) / n_cf) if n_cf else np.nan,
                       obs_max=float(np.max(r['cf_obs'])) if n_cf else np.nan,
                       obs_p99=(float(np.percentile(r['cf_obs'][r['cf_n'] > 0], 99))
                                if n_cf else np.nan),
                       fam_max={g: float(np.max(r['cf_fam'][:, i])) for i, g in
                                enumerate(r['groups']) if g != 'pred'} if n_cf else {},
                       fam_up_s={g: float(np.sum(r['cf_fam'][:, i] > CF_TOL) * dt) for i, g in
                                 enumerate(r['groups']) if g != 'pred'} if n_cf else {},
                       short_max=float(np.max(r['cf_short'])) if n_cf else np.nan)
    return m


def load_run(path):
    d = np.load(path, allow_pickle=False)
    meta = json.loads(str(d['meta']))
    r = {k: d[k] for k in d.files if k != 'meta'}
    r.update(meta)
    return r


def paired(d, higher_better, tol, rng, n_boot=10000):
    from scipy.stats import wilcoxon
    d = d[np.isfinite(d)]
    n = d.size
    if n == 0:
        return None
    idx = rng.integers(0, n, (n_boot, n))
    boot = d[idx].mean(axis=1)
    lo, hi = np.percentile(boot, [2.5, 97.5])
    try:
        p = float(wilcoxon(d).pvalue) if np.any(d != 0) and n >= 2 else 1.0
    except ValueError:
        p = 1.0
    sign = 1.0 if higher_better else -1.0
    return dict(n=int(n), mean=float(d.mean()), median=float(np.median(d)),
                ci=(float(lo), float(hi)), p=p,
                better=int(np.sum(sign * d > tol)), worse=int(np.sum(sign * d < -tol)))


def holm(ps):
    order = np.argsort(ps)
    m = len(ps)
    adj = np.empty(m)
    run = 0.0
    for rank, i in enumerate(order):
        run = max(run, min(1.0, (m - rank) * ps[i]))
        adj[i] = run
    return adj


def cmd_compare(args):
    paths = sorted(glob.glob(os.path.join(args.dir, '*.npz')))
    if not paths:
        raise SystemExit(f'no runs in {args.dir}')
    runs = [load_run(p) for p in paths]
    groups = {}
    for r in runs:
        groups.setdefault((r['bag'], r['shift']), {})[r['config']] = r
    pairs = []
    for p in args.pairs:
        x, _, y = p.partition('/') if '/' in p else p.partition(':')
        pairs.append((x, y))
    lines = []

    def say(s=''):
        print(s)
        lines.append(s)

    say(f'CBF perception replay: {len(runs)} runs in {args.dir}')
    say(f'event: measured arm within {EVENT_GAP:.2f} m of the RECORDED arm. Onsets, searched '
        f'from {args.pre_s:.1f} s before the event to its closest instant (anchor): lead_sep = '
        f'replayed arm {100 * args.sep:.1f} cm farther from the person than the recorded one, '
        f'lead = |q̈_safe − q̈_nom| > {args.theta} rad/s² (any row). "far" = true gap > '
        f'{args.far:.2f} m. Y − X > 0 is better for min_gap*, lead*, gap_onset; worse for the rest')
    say(f'PRIMARY (fixed before looking): min true gap per event, pairs {args.pairs}, '
        f'all events and v_h ≥ {args.speed_bins[-1]:.2f} m/s')
    ev_rows = []                 # (shift, bag, event index, config, metrics)
    run_rows = {}                # (shift, bag, config) -> run metrics
    say('\n── per run ──')
    say(f"{'bag':18s} {'shift':>5s} {'config':14s} {'ev':>3s} {'min gap':>8s} {'t<dsafe':>8s} "
        f"{'depth·t':>8s} {'active':>7s} {'far act':>7s} {'dev p95':>7s} {'jerk99':>7s} "
        f"{'s_obs':>6s} {'s_pred':>6s} {'fallbk':>6s}")
    for (bag, shift), cfgs in sorted(groups.items()):
        first = next(iter(cfgs.values()))
        warm = int(round(args.warmup_s / first['dt_score']))
        ev = [(a, b) for a, b in events(first['gap_ref'], first['dt_score'])
              if a - int(round(args.pre_s / first['dt_score'])) >= warm]
        for c, r in cfgs.items():
            if len(r['gap_ref']) != len(first['gap_ref']) or not np.allclose(
                    r['gap_ref'], first['gap_ref'], equal_nan=True):
                say(f'   WARNING {bag} {c}: gap_ref differs from {first["config"]} '
                    f'(different start/duration?): not paired')
                continue
            m = run_metrics(r, args)
            run_rows[(shift, bag, c)] = m
            say(f"{bag:18s} {100 * shift:4.0f}c {c:14s} {len(ev):3d} {100 * m['min_gap']:+7.1f}c "
                f"{m['t_in']:7.2f}s {1000 * m['depth_t']:6.1f}mms {m['active_s']:6.1f}s "
                f"{m['far_active_s']:6.1f}s {100 * m['dev_p95']:5.1f}cm {m['jerk_p99']:7.0f} "
                f"{m['slack_max'].get('obs', 0):6.3f} {m['slack_max'].get('pred', 0):6.3f} "
                f"{sum(m['levels'][1:]):6d}")
            for i, row in enumerate(event_metrics(r, ev, args)):
                ev_rows.append((shift, bag, i, c, row))
    table = {}
    for shift, bag, i, c, row in ev_rows:
        table.setdefault((shift, bag, i), {})[c] = row
    if args.min_truth_cov > 0.0:     # configuration free: the same events leave every config
        drop = [k for k, v in table.items()
                if min(row['truth_cov'] for row in v.values()) < args.min_truth_cov]
        say(f'\nevents with truth coverage < {args.min_truth_cov:.0%} excluded: {len(drop)} '
            f'of {len(table)}')
        for k in drop:
            del table[k]
        ev_rows = [e for e in ev_rows if (e[0], e[1], e[2]) in table]
    answers(table, run_rows, args, say)
    rng = np.random.default_rng(0)
    bins = [0.0] + list(args.speed_bins) + [np.inf]
    summary = {}
    for shift in sorted({k[0] for k in table}):
        keys = [k for k in table if k[0] == shift]
        vh = np.array([next(iter(table[k].values()))['v_h'] for k in keys])
        say(f'\n══ shift {100 * shift:.0f} cm: {len(keys)} events '
            f'({", ".join(f"{b}: {sum(1 for k in keys if k[1] == b)}" for b in sorted({k[1] for k in keys}))}); '
            f'person closing speed v_h p25/p50/p75/max '
            f'{np.percentile(vh, 25):.2f}/{np.percentile(vh, 50):.2f}/'
            f'{np.percentile(vh, 75):.2f}/{vh.max():.2f} m/s' if len(keys) else '')
        if not keys:
            continue
        strata = [('all', np.ones(len(keys), bool))]
        for lo, hi in zip(bins[:-1], bins[1:]):
            strata.append((f'v_h {lo:.2f}-{hi:.2f}', (vh >= lo) & (vh < hi)))
        cfg_names = sorted({c for k in keys for c in table[k]})
        say('per-config event medians (all events): ' + '; '.join(
            f"{c}: gap {100 * np.median([table[k][c]['min_gap'] for k in keys if c in table[k]]):.1f} cm, "
            f"lead_sep {1000 * np.median([table[k][c]['lead_sep'] for k in keys if c in table[k]]):.0f} ms, "
            f"moved away {np.mean([table[k][c]['reacted_sep'] for k in keys if c in table[k]]):.0%}"
            for c in cfg_names))
        primary_p = []
        for sname, mask in strata:
            sel = [k for k, mk in zip(keys, mask) if mk]
            if not sel:
                continue
            say(f'\n── {sname} m/s: {len(sel)} events ──' if sname != 'all'
                else f'\n── all events: {len(sel)} ──')
            say(f"   {'pair (Y − X)':24s} {'metric':14s} {'n':>3s} {'mean':>8s} {'95% CI':>17s} "
                f"{'median':>8s} {'better':>6s} {'worse':>6s} {'p':>7s}")
            for x, y in pairs:
                both = [k for k in sel if x in table[k] and y in table[k]]
                if not both:
                    continue
                for metric in args.metrics:
                    d = np.array([table[k][y][metric] - table[k][x][metric] for k in both])
                    res = paired(d, HIGHER_BETTER[metric], TOL[metric], rng)
                    if res is None:
                        continue
                    unit, scale = UNITS[metric]
                    say(f"   {y + ' − ' + x:24s} {metric:14s} {res['n']:3d} "
                        f"{scale * res['mean']:+7.1f} [{scale * res['ci'][0]:+6.1f},"
                        f"{scale * res['ci'][1]:+6.1f}] {scale * res['median']:+7.1f} "
                        f"{res['better']:6d} {res['worse']:6d} {res['p']:7.4f}  {unit}")
                    summary.setdefault(f'{100 * shift:.0f}cm', {}).setdefault(
                        sname, {})[f'{y}-{x}:{metric}'] = res
                    if metric == 'min_gap' and (sname == 'all' or sname == strata[-1][0]):
                        primary_p.append((f'{sname} {y}−{x}', res['p']))
        if primary_p:
            adj = holm(np.array([p for _, p in primary_p]))
            say('\n   primary, Holm-adjusted p: ' + '; '.join(
                f'{name}: {pa:.4f}' for (name, _), pa in zip(primary_p, adj)))
    tag = args.tag
    with open(os.path.join(args.dir, f'report{tag}.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(os.path.join(args.dir, f'events{tag}.json'), 'w') as f:
        json.dump([dict(shift=s, bag=b, event=i, config=c, **row)
                   for s, b, i, c, row in ev_rows], f, indent=1)
    with open(os.path.join(args.dir, f'summary{tag}.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    with open(os.path.join(args.dir, f'runs{tag}.json'), 'w') as f:
        json.dump([dict(shift=sh, bag=b, config=c, **m) for (sh, b, c), m in run_rows.items()],
                  f, indent=1)
    print(f'\n-> {args.dir}/report{tag}.txt, events{tag}.json, summary{tag}.json, runs{tag}.json')


def answers(table, run_rows, args, say):
    """Per shift and configuration, over the 3 bags: the figures, said how they are
    aggregated (mean / median / sum over events, or over runs)."""
    order = ['nominal', 'depth', 'tracker_raw', 'tracker_pos', 'tracker_vel', 'tracker_raw_fd',
             'tracker_raw_fd0', 'tracker_nocov', 'tracker', 'pred_raw', 'pred_raw0', 'pred_nocov',
             'pred', 'pred2s']
    cfgs = sorted({c for v in table.values() for c in v},
                  key=lambda c: (order.index(c.split(':')[0]) if c.split(':')[0] in order
                                 else 99, c))
    for shift in sorted({k[0] for k in table}):
        keys = [k for k in table if k[0] == shift]
        bags = sorted({k[1] for k in keys})
        say(f'\n══ SUMMARY shift {100 * shift:.0f} cm: {len(keys)} events over {len(bags)} bags '
            f'(event figures over events; run figures summed over the bags) ══')
        # truth coverage, configuration free (from any configuration's runs)
        for b in bags:
            m = next((run_rows[(shift, b, c)] for c in cfgs if (shift, b, c) in run_rows), None)
            if m is None:
                continue
            ev_b = [table[k] for k in keys if k[1] == b]
            cov = [next(iter(v.values()))['truth_cov'] for v in ev_b]
            say(f'   truth {b:16s}: run {m["dur_s"]:.0f} s, truth present {m["truth_present_s"]:.1f} s, '
                f'nobody seen by truth {m["truth_absent_s"]:.1f} s, keypoint the tracker has but the '
                f'truth lacks {m["truth_missing_s"]:.1f} s; events {len(ev_b)}, truth coverage '
                f'in events mean {np.mean(cov):.0%} min {np.min(cov):.0%}, '
                f'<90%: {sum(c < 0.9 for c in cov)}' if ev_b else f'   truth {b}: no events')
        hdr = (f"   {'config':13s} {'n':>3s} {'gap mean':>8s} {'gap med':>7s} {'gapD':>6s} "
               f"{'gapDp':>6s} {'lsep mean':>9s} {'lsep|re':>7s} {'lsep med':>8s} {'noR_sep':>7s} "
               f"{'noR_act':>7s} {'dev mean':>8s} {'dev med':>7s} {'t_in Σev':>8s} "
               f"{'jerk50':>6s} {'jerk95':>6s} {'slew%':>6s}")
        say('\n   per event (gap* in cm: mean over events; gapD = raw depth cloud, gapDp = raw depth '
            'cloud of the person only; lsep in ms: mean over all events (0 if no separation), '
            'mean over the events that separated, median; noR = events with no separation / no '
            'activity onset; dev = per-event max flange deviation, cm; t_in Σev = time under '
            'd_safe summed over events, s; jerk at the QP rate, median over events of the '
            'per-event p50 / p95, rad/s³; slew% = share of QP ticks with a joint on the slew box)')
        say(hdr)
        for c in cfgs:
            rows = [table[k][c] for k in keys if c in table[k]]
            if not rows:
                continue
            f = lambda key: np.array([r[key] for r in rows], float)
            gd, gdp = f('min_gap_depth'), f('min_gap_depth_person')
            ls, re = f('lead_sep'), np.array([r['reacted_sep'] for r in rows])
            say(f"   {c:13s} {len(rows):3d} {100 * np.mean(f('min_gap')):+8.1f} "
                f"{100 * np.median(f('min_gap')):+7.1f} "
                f"{100 * np.mean(gd[np.isfinite(gd)]) if np.isfinite(gd).any() else np.nan:+6.1f} "
                f"{100 * np.mean(gdp[np.isfinite(gdp)]) if np.isfinite(gdp).any() else np.nan:+6.1f} "
                f"{1000 * np.mean(ls):9.0f} {1000 * np.mean(ls[re]) if re.any() else np.nan:7.0f} "
                f"{1000 * np.median(ls):8.0f} {int(np.sum(~re)):7d} "
                f"{int(sum(not r['reacted'] for r in rows)):7d} {100 * np.mean(f('dev_max')):8.1f} "
                f"{100 * np.median(f('dev_max')):7.1f} {np.sum(f('t_in')):8.2f} "
                f"{np.median(f('jerk_p50')):6.0f} {np.median(f('jerk_p95')):6.0f} "
                f"{100 * np.nanmean(f('slew_frac')):6.2f}")
        say('\n   per run, summed over the bags [s] (t_in_ok / far*_vis: only samples where the '
            'truth has every keypoint the tracker has; far = true gap > '
            f'{args.far:.2f} m; far_act = any row moved q̈ by > {args.theta} rad/s² (old metric, '
            'counts no-truth as far); vis = person seen and far; −nom = minus the nominal run of '
            'the same bag; person/depth rows = |q̈ − q̈ without those rows| > theta)')
        say(f"   {'config':13s} {'t_in':>6s} {'t_in_ok':>7s} {'far_act':>7s} {'far_vis':>7s} "
            f"{'vis−nom':>7s} {'vis_far':>7s} {'person':>7s} {'depthR':>7s} {'dev p95':>7s} "
            f"{'jerk50':>6s} {'jerk95':>6s} {'slew%':>6s} {'s_obs>0':>7s}")
        for c in cfgs:
            ms = [run_rows[(shift, b, c)] for b in bags if (shift, b, c) in run_rows]
            if not ms:
                continue
            nom = [run_rows.get((shift, b, 'nominal')) for b in bags if (shift, b, c) in run_rows]
            g = lambda key: float(np.sum([m.get(key, np.nan) for m in ms]))
            vis_nom = (g('far_active_vis_s') - float(np.sum([n['far_active_vis_s'] for n in nom]))
                       if all(n is not None for n in nom) else np.nan)
            say(f"   {c:13s} {g('t_in'):6.2f} {g('t_in_ok'):7.2f} {g('far_active_s'):7.1f} "
                f"{g('far_active_vis_s'):7.1f} {vis_nom:7.1f} {g('vis_far_s'):7.0f} "
                f"{g('far_person_vis_s'):7.1f} {g('far_depthrows_vis_s'):7.1f} "
                f"{100 * np.mean([m['dev_p95'] for m in ms]):6.1f}c "
                f"{np.mean([m['jerk_p50'] for m in ms]):6.0f} "
                f"{np.mean([m['jerk_p95'] for m in ms]):6.0f} "
                f"{100 * np.mean([m.get('slew_frac', np.nan) for m in ms]):6.2f} "
                f"{g('s_obs_active_s'):7.1f}")
        cf = [(c, b, run_rows[(shift, b, c)]['cf']) for c in cfgs for b in bags
              if (shift, b, c) in run_rows and run_rows[(shift, b, c)].get('cf', {}).get('ticks')]
        if cf:
            say('\n   prediction rows vs safety slack: the same QP tick solved with and without the '
                f'prediction rows (eps 1e-6); rise = s_obs(with) − s_obs(without) > {CF_TOL} m/s²')
            for c, b, x in cf:
                say(f"   {c:13s} {b:16s} ticks with pred rows {x['ticks']:8.0f}, s_obs rises in "
                    f"{x['up']:6.0f} ({100 * x['up_frac']:.2f} %), largest rise s_obs "
                    f"{x['obs_max']:.4f}, obstacle-row shortfall {x['short_max']:.4f} m/s²; "
                    f"p99 of the per-window max {x['obs_p99']:.4f}")
                say('   ' + ' ' * 31 + 'per family, largest rise [m/s²] / time with a rise '
                    '[s]: ' + ', '.join(f"{g} {x['fam_max'][g]:.3f}/{x['fam_up_s'][g]:.1f}"
                                        for g in x['fam_max']))


# ═════════════════════════════════════════════════════════════════════════════
#  Forecast check: constant velocity vs "the arm stays where it is"
# ═════════════════════════════════════════════════════════════════════════════

def cmd_forecast(args):
    """Error of the published state's forecast p + v·T against the measured keypoint at
    t + T, next to the error of p alone, projected on the direction to the recorded arm
    (the only component a barrier reads). Frames within --near of the arm only."""
    import rclpy
    os.environ.setdefault('ROS_DOMAIN_ID', '87')
    if not os.environ.get('CYCLONEDDS_URI'):   # docker/cyclonedds.xml keeps DDS on lo; LOCALHOST_ONLY on top fails
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init()
    from franka_experiments.utils.cbf_state_rows import NV  # noqa: F401
    F = Filter(parse_config('nominal', {})['params'])
    hr = HumanRows(['left'])
    kin = Kin(F.kin.model, list(dict.fromkeys(list(hr.robot_cfg['segment_links'])
                                              + list(capsule_frames()))))
    say = print
    horizons = args.horizons
    say(f'forecast check: horizons {horizons} s after CAPTURE (the filter sees the state '
        f'{T_CAM * 1000:.0f} ms late, so its prediction row at T looks T + {T_CAM:.2f} s ahead)')
    say('err_n = |n̂ᵀ(forecast − measured)|, n̂ = keypoint → nearest control point of the '
        'recorded arm; skill = 1 − med(cv)/med(still)')
    agg = {T: dict(cv=[], st=[], cvm=[], stm=[]) for T in horizons}
    for path in args.replays:
        rec = Recording(path)
        # control-point centres of the recorded arm at each frame
        q = rec.joints_at(rec.t)
        cps_c = [np.array([cp['position'] for cp in hr.control_points(kin.transforms(qi))])
                 for qi in q]
        for T in horizons:
            tru = rec.truth(rec.t + T)
            for s in rec.sides:
                p = rec.pub[s]
                for i in range(4):
                    ok = p['pub'] & p['valid'][:, i] & tru[s][1][:, i]
                    for f in np.flatnonzero(ok):
                        pos, vel, z = p['pos'][f, i], p['vel'][f, i], tru[s][0][f, i]
                        dvec = cps_c[f] - pos
                        dn = np.linalg.norm(dvec, axis=1)
                        m = int(np.argmin(dn))
                        if dn[m] > args.near:
                            continue
                        nh = dvec[m] / max(dn[m], 1e-9)
                        e_cv = abs(nh @ (pos + vel * T - z))
                        e_st = abs(nh @ (pos - z))
                        agg[T]['cv'].append(e_cv)
                        agg[T]['st'].append(e_st)
                        if abs(nh @ vel) > args.moving:
                            agg[T]['cvm'].append(e_cv)
                            agg[T]['stm'].append(e_st)
    say(f"\n{'T [s]':>6s} {'n':>7s} {'cv p50':>7s} {'still p50':>9s} {'cv p90':>7s} "
        f"{'still p90':>9s} {'skill':>6s} | moving (|n̂ᵀv| > {args.moving} m/s): "
        f"{'n':>6s} {'cv p50':>7s} {'still p50':>9s} {'skill':>6s}")
    for T in horizons:
        a = {k: np.array(v) for k, v in agg[T].items()}
        if not a['cv'].size:
            continue
        sk = 1 - np.median(a['cv']) / max(np.median(a['st']), 1e-9)
        skm = (1 - np.median(a['cvm']) / max(np.median(a['stm']), 1e-9)) if a['cvm'].size else np.nan
        say(f"{T:6.2f} {a['cv'].size:7d} {100 * np.median(a['cv']):6.1f}c "
            f"{100 * np.median(a['st']):8.1f}c {100 * np.percentile(a['cv'], 90):6.1f}c "
            f"{100 * np.percentile(a['st'], 90):8.1f}c {sk:+6.2f} | "
            f"{a['cvm'].size:6d} {100 * np.median(a['cvm']) if a['cvm'].size else np.nan:6.1f}c "
            f"{100 * np.median(a['stm']) if a['stm'].size else np.nan:8.1f}c {skm:+6.2f}")
    F.destroy()
    rclpy.shutdown()


# ═════════════════════════════════════════════════════════════════════════════

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run', help='closed-loop replays')
    r.add_argument('replays', nargs='+', help='human_kf_consistency.py replay .npz files')
    r.add_argument('--configs', nargs='+', default=['depth', 'tracker', 'pred'])
    r.add_argument('--shift-m', nargs='+', type=float, default=[0.0])
    r.add_argument('--set', action='append', help='cbf_safety_filter override key=value (all configs)')
    r.add_argument('--bag-dir', default='', help='directory of the bags (default: path in the .npz)')
    r.add_argument('--t-cam', type=float, default=T_CAM)
    r.add_argument('--t-depth', type=float, default=T_DEPTH)
    r.add_argument('--start-s', type=float, default=0.0)
    r.add_argument('--duration-s', type=float, default=0.0)
    r.add_argument('--jobs', type=int, default=1)
    r.add_argument('--erase-margin', type=float, default=0.04,
                   help='[m] depth points this close to the RECORDED arm are erased')
    r.add_argument('--domain-base', type=int, default=80)
    r.add_argument('--force', action='store_true', help='redo runs whose output exists')
    r.add_argument('--nominal', default='pd', choices=('pd', 'osc'),
                   help='pd: unbounded joint PD on the recorded joints; osc: bounded like the OSC commanders')
    r.add_argument('--ref-lp', type=float, default=0.0,
                   help='[Hz] zero-phase low-pass of the recorded arm the nominal tracks (0 = as recorded)')
    r.add_argument('--twin', action='store_true',
                   help='the FR3 twin (rt_torque_controller law, libfranka limits, armature, reflex) instead of a double integrator')
    r.add_argument('--out', required=True)
    c = sub.add_parser('compare', help='paired statistics over the runs of a directory')
    c.add_argument('dir')
    c.add_argument('--pairs', nargs='+', default=['depth:tracker', 'tracker:pred', 'depth:pred'],
                   help='X:Y, reported as Y − X (use X/Y when a name has a colon)')
    c.add_argument('--metrics', nargs='+', default=['min_gap', 'min_gap_depth',
                                                   'min_gap_depth_person', 't_in', 'depth_t',
                                                   'lead_sep', 'lead', 'gap_onset',
                                                   'corr_peak', 'corr_int', 'jerk_p50',
                                                   'jerk_p95', 'slew_frac', 'dev_max'])
    c.add_argument('--sep', type=float, default=0.005,
                   help='[m] replayed arm farther from the person than the recorded one: '
                        'the separation onset (lead_sep)')
    c.add_argument('--theta', type=float, default=0.5,
                   help='[rad/s²] |q̈_safe − q̈_nom| that counts as a reaction')
    c.add_argument('--pre-s', type=float, default=1.0, help='onset search before the event')
    c.add_argument('--far', type=float, default=0.40, help='[m] "far from the person"')
    c.add_argument('--warmup-s', type=float, default=1.0,
                   help='[s] start of each run left out (the filter\'s first step)')
    c.add_argument('--speed-bins', nargs='+', type=float, default=[0.25, 0.5],
                   help='[m/s] strata of the person\'s closing speed v_h')
    c.add_argument('--min-truth-cov', type=float, default=0.0,
                   help='leave out events whose truth coverage is below this (configuration '
                        'free: the same events leave every configuration)')
    c.add_argument('--tag', default='', help='suffix of the output files')
    f = sub.add_parser('forecast', help='constant velocity vs still, against the measurements')
    f.add_argument('replays', nargs='+')
    f.add_argument('--horizons', nargs='+', type=float, default=[0.1, 0.2, 0.3, 0.5])
    f.add_argument('--near', type=float, default=0.6, help='[m] keypoints this close to the arm')
    f.add_argument('--moving', type=float, default=0.2, help='[m/s] |n̂ᵀv| of a moving keypoint')
    args = ap.parse_args(argv)
    {'run': cmd_run, 'compare': cmd_compare, 'forecast': cmd_forecast}[args.cmd](args)


if __name__ == '__main__':
    main()
