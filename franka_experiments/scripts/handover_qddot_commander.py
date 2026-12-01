#!/usr/bin/env python3
"""Handover commander: the Pentagon qddot controller with the reference moved to the hand.

  target   palm + standoff_m along +z of the base (same x / y), never farther than max_target_step_m
           from the TCP; hand not trusted (measured, known physical hand, confidence >= min_confidence,
           <= hand_timeout_s old) -> target on the TCP, the path brakes
  path     second-order reference (target_response_s) bounded in velocity and acceleration; the velocity
           bound drops when the palm comes closer than the standoff (near_velocity_m_s below
           near_distance_m, full above slow_distance_m)
  observer used by the grasp executor only (handover_grasp.py: pause / abort of the approach); following
           the palm, stopping or slowing on RETREATING lagged behind a hand that moves around (12/10 sim.)
  test     follow_hand false: hold the start pose + test_offset_xyz
  gripper  open / close through gripper_controller/set_gripper (std_srvs/SetBool), the code of the
           former workspace_gripper_cycle test
"""

import numpy as np
from franka_msgs.msg import HandoverDistance, HandoverObserver, HandState
from std_srvs.srv import SetBool

from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander
from franka_experiments.utils.node_runtime import run_node_main


class Gripper:
    """Franka hand through the gripper_controller service: close (True) / open (False)."""

    TIMEOUT_S = 5.0

    def __init__(self, node, service):
        self.node, self.client = node, node.create_client(SetBool, service)
        self.future, self.deadline = None, 0.0

    def command(self, close):
        if not self.client.service_is_ready():
            self.node.get_logger().warn(f'{self.client.srv_name} not ready — gripper command skipped')
            return
        self.future = self.client.call_async(SetBool.Request(data=bool(close)))
        self.deadline = self.node.get_clock().now().nanoseconds * 1e-9 + self.TIMEOUT_S
        self.node.get_logger().info(f'Gripper {"CLOSE" if close else "OPEN"}')

    def settled(self):
        """True once the last request answered, timed out, or never went."""
        if self.future is None:
            return True
        if self.future.done():
            try:
                response = self.future.result()
                if response is not None and not response.success:
                    self.node.get_logger().warn(f'Gripper refused: {response.message}')
            except Exception as exc:
                self.node.get_logger().warn(f'Gripper call failed: {exc}')
        elif self.node.get_clock().now().nanoseconds * 1e-9 < self.deadline:
            return False
        else:
            self.node.get_logger().warn('Gripper did not answer — continuing')
        self.future = None
        return True


def quintic(p0, v0, a0, p1, v1, T):
    """Coefficients (6 x 3) of the 5th-order polynomial from (p0, v0, a0) to (p1, v1, a = 0) in T s: the minimum-jerk profile of the
    pentagon trajectory (utils/trajectory.py) between arbitrary boundary states."""
    T2, T3, T4, T5 = T * T, T ** 3, T ** 4, T ** 5
    c0, c1, c2 = p0, v0, 0.5 * a0
    d = p1 - (c0 + c1 * T + c2 * T2)
    dv = v1 - (c1 + 2 * c2 * T)
    da = -(2 * c2)
    c3 = (10 * d - 4 * dv * T + 0.5 * da * T2) / T3
    c4 = (-15 * d + 7 * dv * T - da * T2) / T4
    c5 = (6 * d - 3 * dv * T + 0.5 * da * T2) / T5
    return np.array([c0, c1, c2, c3, c4, c5])


class OneEuro:
    """One-Euro filter (Casiez, Roussel, Vogel, CHI 2012): a low-pass whose cut-off grows with the speed of the signal: still -> strong
    smoothing (no jitter), moving -> little lag. Vector version, per axis cut-off from the speed norm. Returns (value, derivative)."""

    def __init__(self, min_cutoff=1.0, beta=2.0, d_cutoff=2.0):
        self.mc, self.beta, self.dc = min_cutoff, beta, d_cutoff
        self.x, self.dx, self.t = None, np.zeros(3), None

    @staticmethod
    def _alpha(cutoff, dt):
        r = 2.0 * np.pi * cutoff * dt
        return r / (r + 1.0)

    def __call__(self, t, x):
        x = np.asarray(x, float)
        if self.x is None or self.t is None or not 0.0 < t - self.t < 0.5:
            self.x, self.dx, self.t = x.copy(), np.zeros(3), t
            return self.x.copy(), self.dx.copy()
        dt = t - self.t
        self.t = t
        dx = (x - self.x) / dt
        ad = self._alpha(self.dc, dt)
        self.dx = ad * dx + (1.0 - ad) * self.dx
        a = self._alpha(self.mc + self.beta * float(np.linalg.norm(self.dx)), dt)
        self.x = a * x + (1.0 - a) * self.x
        return self.x.copy(), self.dx.copy()


def smin(u):
    """Minimum-jerk progress 0 -> 1 and its first two derivatives in u."""
    u = float(np.clip(u, 0.0, 1.0))
    return (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5, 30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4, 60 * u - 180 * u ** 2 + 120 * u ** 3)


class MinJerkTrajectory:
    """12/11/2026 (the user: "not the follower of the KUKA: the classic node of the Franka repo making a trajectory, the tracker + object
    points as its points; as smooth as Mattia's CBF motion"). target_filter_order 5: a minimum-jerk trajectory (C2, as the per-side profiles
    of the pentagon) from the reference's own state to the goal (pregrasp / grasp / standoff over the palm: tracker + object). The goal is
    first cleaned of the tracker's jumps (median of the last goal_median_s, then a dead band), and the trajectory is re-planned only
    when the goal moved more than replan_m, from the reference's p, v, a (no step). Duration from the distance and the limits of the
    minimum-jerk profile: peak speed 1.875 d/T, peak acceleration 5.77 d/T^2, peak jerk 60 d/T^3. The reference is never tied to the
    measured TCP (the old _step_to moved the target with the arm: a loop that shook it)."""

    def __init__(self):
        self.coef, self.t0, self.T, self.goal, self.hist = None, 0.0, 0.0, None, []

    def eval(self, t):
        if self.coef is None:
            return None
        x = float(np.clip(t - self.t0, 0.0, self.T))
        c = self.coef
        p = c[0] + c[1] * x + c[2] * x ** 2 + c[3] * x ** 3 + c[4] * x ** 4 + c[5] * x ** 5
        v = c[1] + 2 * c[2] * x + 3 * c[3] * x ** 2 + 4 * c[4] * x ** 3 + 5 * c[5] * x ** 4
        a = 2 * c[2] + 6 * c[3] * x + 12 * c[4] * x ** 2 + 20 * c[5] * x ** 3
        if t - self.t0 > self.T:  # arrived: hold
            v, a = np.zeros(3), np.zeros(3)
        return p, v, a

    def step(self, t, target, p, v, a, vmax, amax, jmax, median_s, replan_m, t_min, replan_s=0.1, vgoal_max=0.3, v_ext=None,
             t_max=10.0, hurry=0.7):
        self.hist = [h for h in self.hist if t - h[0] <= max(median_s, 0.3)] + [(t, np.asarray(target, float).copy())]
        recent = np.array([h[1] for h in self.hist if t - h[0] <= median_s])
        goal = np.median(recent, axis=0)
        if getattr(self, 'euro', None) is not None:  # 12/11 night: One-Euro instead of the median (less lag at the same jitter)
            goal, _ = self.euro(t, target)
        goal = goal + getattr(self, 'lead_s', 0.0) * getattr(self, 'vg_last', np.zeros(3))  # latency of the tracker, compensated
        # the goal's own velocity (a moving hand): least-squares slope over the last 0.3 s of goals, capped. The trajectory ends ON the
        # moving goal with its velocity (feed-forward, as the KUKA follow), not at rest behind it
        th = np.array([h[0] for h in self.hist]); X = np.array([h[1] for h in self.hist])
        vg = np.zeros(3)
        if len(th) >= 5 and th[-1] - th[0] > 0.1:
            tc = th - th.mean()
            vg = (tc[:, None] * (X - X.mean(0))).sum(0) / max(float(tc @ tc), 1e-9)
            n = float(np.linalg.norm(vg))
            if n > vgoal_max:
                vg *= vgoal_max / n
        if v_ext is not None:  # the hand estimator's velocity (W75) instead of the slope of the goals
            vg = np.asarray(v_ext, float).copy()
            n = float(np.linalg.norm(vg))
            if n > vgoal_max:
                vg *= vgoal_max / n
        self.vg_last = vg.copy()
        due = self.coef is None or t - self.t0 >= replan_s or float(np.linalg.norm(goal - self.goal)) > replan_m
        if due:
            d = float(np.linalg.norm(goal - p))
            T = max(t_min, 1.875 * d / max(vmax, 1e-3), np.sqrt(5.77 * d / max(amax, 1e-3)), (60.0 * d / max(jmax, 1e-3)) ** (1.0 / 3.0))
            if self.coef is not None and t - self.t0 < self.T and hurry > 0.0:  # never hurry a running motion: at least what was left of it
                T = max(T, hurry * (self.T - (t - self.t0)))
            # 12/11 night: a short horizon (MPC-like re-planning, Yang et al. 2022): far goals are reached through successive short plans
            # whose end moves on with the goal (feed-forward), not one long plan that lags behind it (780 ms of delay on the hand)
            T = min(T, t_max)
            # the goal where it will be at the end (its velocity x T, at most 5 cm ahead)
            lead = vg * T
            nl = float(np.linalg.norm(lead))
            if nl > 0.05:
                lead *= 0.05 / nl
            self.coef, self.t0, self.T, self.goal = quintic(p, v, a, goal + lead, vg, T), t, T, goal
        r = self.eval(t)
        if t - self.t0 > self.T:  # arrived before the next plan: ride on with the goal
            return r[0] + vg * (t - self.t0 - self.T), vg, np.zeros(3)
        return r


class HandoverPath:
    """Reference for the Pentagon controller: p, v, a towards desired_position()."""

    def __init__(self, node):
        self.node = node
        self.p, self.v, self.a = None, np.zeros(3), np.zeros(3)
        self.stamp_ns = None
        self.traj = MinJerkTrajectory()

    def position(self, s):
        now = self.node.get_clock().now().nanoseconds
        dt = (now - self.stamp_ns) * 1e-9 if self.stamp_ns is not None else 0.0
        self.stamp_ns = now
        if self.p is None or not 0.0 < dt <= 0.1:
            self.p = self.node._p_ee.copy()
            self.v.fill(0.0)
            self.a.fill(0.0)
            return self.p

        # one continuous reference, through hand switches and reacquisition: bounded deceleration
        # instead of an abrupt v = 0 when the hand is lost
        param = lambda name: float(self.node.get_parameter(name).value)
        target = self.node.desired_position()
        order = int(param('target_filter_order'))
        # 12/11 night: a hybrid: the approach with the 3rd-order filter + W75 feed-forward (responsive), the descent onto the object
        # (APPROACH) with the minimum-jerk trajectory (jerk 5-7 against 19 m/s3, straight). descent_filter_order 0: the same everywhere
        if int(param('descent_filter_order')) > 0 and getattr(self.node, '_phase', None) == 'APPROACH':
            order = int(param('descent_filter_order'))
        if order == 5:
            if self.traj.__dict__.get('euro') is None and str(self.node.get_parameter('goal_filter').value) == 'oneeuro':
                self.traj.euro = OneEuro(param('euro_min_cutoff_hz'), param('euro_beta'), 2.0)
            self.traj.lead_s = param('goal_lead_s')
            ride = self._ride(now * 1e-9, target, param)
            if ride is not None:
                return ride
            vmax, amax, jmax = max(0.05, self.node.velocity_limit()), param('max_target_acceleration_m_s2'), param('max_target_jerk_m_s3')
            if getattr(self.node, '_phase', None) == 'APPROACH':  # the descent onto the object: slow and soft, as the KUKA's (5-6 cm/s)
                vmax, amax, jmax = min(vmax, param('descent_velocity_m_s')), min(amax, param('descent_acceleration_m_s2')), min(jmax, param('descent_jerk_m_s3'))
            v_ext = None
            if str(self.node.get_parameter('goal_velocity_source').value) == 'w75' and self.node.hand_trusted():
                v_ext = getattr(self.node, '_hand_velocity', None)
            r = self.traj.step(now * 1e-9, target, self.p, self.v, self.a, vmax, amax, jmax, param('goal_median_s'),
                               param('replan_m'), param('min_motion_s'), v_ext=v_ext, t_max=param('traj_t_max_s'), hurry=param('traj_hurry'))
            self.p[:], self.v[:], self.a[:] = r
            return self.p
        if order == 3:
            # 10/11 (the user: the way to the pregrasp as fluid as the KUKA's): the KUKA follow node's target shaping
            # (kuka_thales_experiments/nodes/handover_follow.py, 8/11): critically damped third-order filter (continuous
            # acceleration), jerk and acceleration capped by norm, then the speed bound. Small moves stay in the linear part
            w = param('target_omega')
            # 12/11 night: the KUKA follow's feed-forward (handover_follow goal_velocity_ff 0.7): the filter tracks the hand's velocity (W75
            # estimate) instead of chasing it from rest. target_ff 0: as before
            v_goal = np.zeros(3)
            if param('target_ff') > 0.0 and self.node.hand_trusted():
                v_goal = param('target_ff') * np.asarray(getattr(self.node, '_hand_velocity', np.zeros(3)), float)
                n = float(np.linalg.norm(v_goal))
                if n > 0.3:
                    v_goal *= 0.3 / n
            j = w ** 3 * (target - self.p) + 3.0 * w * w * (v_goal - self.v) - 3.0 * w * self.a
            nj, jmax = float(np.linalg.norm(j)), param('max_target_jerk_m_s3')
            if jmax > 0.0 and nj > jmax:
                j *= jmax / nj
            a = self.a + j * dt
            na, amax = float(np.linalg.norm(a)), param('max_target_acceleration_m_s2')
            if na > amax > 0.0:
                a *= amax / na
            v = self.v + a * dt
            sv, vmax = float(np.linalg.norm(v)), max(0.0, self.node.velocity_limit())
            if sv > vmax:
                v *= vmax / max(sv, 1e-12)
                a -= max(0.0, float(a @ v) / max(float(v @ v), 1e-12)) * v  # no push past the cap
            self.p += 0.5 * (self.v + v) * dt
            self.v[:], self.a[:] = v, a
            return self.p
        omega = 1.0 / max(0.01, param('target_response_s'))
        # critically damped second order, then acceleration and velocity clipped by norm
        accel = omega**2 * (target - self.p) - 2.0 * omega * self.v
        accel *= min(1.0, max(0.0, param('max_target_acceleration_m_s2'))
                     / max(float(np.linalg.norm(accel)), 1e-12))
        velocity = self.v + accel * dt
        velocity *= min(1.0, max(0.0, self.node.velocity_limit())
                        / max(float(np.linalg.norm(velocity)), 1e-12))

        self.a[:] = (velocity - self.v) / dt
        self.p += 0.5 * (self.v + velocity) * dt
        self.v[:] = velocity
        return self.p

    def _ride(self, t, target, param):
        """12/11 night, descent_mode ride: in APPROACH the reference rides on the (filtered) grasp point - it follows the hand's motion as it
        is - while the offset from it (the pregrasp distance along the approach) shrinks on its own minimum-jerk profile (Huber et al.
        2008: minimum-jerk profiles for hand-over motions). The descent is no longer re-planned towards a moving point."""
        if str(self.node.get_parameter('descent_mode').value) != 'ride' or getattr(self.node, '_phase', None) != 'APPROACH':
            self._ride_state = None
            return None
        if self.__dict__.get('_ride_filter') is None:
            self._ride_filter = OneEuro(param('euro_min_cutoff_hz'), param('euro_beta'), 2.0)
        g, gd = self._ride_filter(t, target)
        if str(self.node.get_parameter('goal_velocity_source').value) == 'w75' and self.node.hand_trusted():
            gd = np.asarray(getattr(self.node, '_hand_velocity', gd), float)  # the W75 estimate of the hand estimator
        st = self.__dict__.get('_ride_state')
        if st is None:
            o0 = self.p - g
            d = float(np.linalg.norm(o0))
            T = max(0.6, 1.875 * d / param('descent_velocity_m_s'), np.sqrt(5.77 * d / param('descent_acceleration_m_s2')),
                    (60.0 * d / param('descent_jerk_m_s3')) ** (1.0 / 3.0))
            st = self._ride_state = dict(t0=t, o0=o0, T=T, v0=self.v.copy())
        u = (t - st['t0']) / st['T']
        s, ds, dds = smin(u)
        # the reference's own velocity at the switch decays over the first 0.3 s: no step in the velocity
        k = float(np.exp(-(t - st['t0']) / 0.15))
        p = g + st['o0'] * (1.0 - s)
        v = gd * min(1.0, param('ride_ff')) - st['o0'] * ds / st['T'] + k * (st['v0'] - gd)
        a = -st['o0'] * dds / st['T'] ** 2
        self.p[:], self.v[:], self.a[:] = p, v, a
        return self.p

    def velocity(self, s, s_dot):
        return self.v

    def acceleration(self, s, s_dot, s_ddot):
        return self.a


class HandoverQddotCommander(PentagonQddotCommander):

    def __init__(self):
        super().__init__()
        for name, value in (('follow_hand', False), ('test_offset_xyz', [0.0, 0.0, 0.0]),
                            ('standoff_m', 0.20), ('hand_timeout_s', 0.20), ('min_confidence', 0.70),
                            ('max_target_step_m', 0.10), ('max_target_velocity_m_s', 0.40),
                            ('max_target_acceleration_m_s2', 1.5), ('target_response_s', 0.10),
                            ('target_filter_order', 2), ('target_omega', 12.0), ('max_target_jerk_m_s3', 12.0),
                            ('goal_median_s', 0.15), ('replan_m', 0.01), ('min_motion_s', 0.4),  # target_filter_order 5
                            ('descent_velocity_m_s', 0.10), ('descent_acceleration_m_s2', 0.4), ('descent_jerk_m_s3', 4.0),
                            ('goal_filter', 'median'), ('euro_min_cutoff_hz', 1.0), ('euro_beta', 2.0), ('goal_lead_s', 0.0),
                            ('descent_mode', 'replan'), ('ride_ff', 1.0), ('goal_velocity_source', 'fit'), ('traj_t_max_s', 10.0), ('traj_hurry', 0.7), ('target_ff', 0.0), ('descent_filter_order', 0), ('free_target', False),
                            ('near_distance_m', 0.12), ('slow_distance_m', 0.20), ('near_velocity_m_s', 0.15),
                            ('gripper_service', 'gripper_controller/set_gripper')):
            self.declare_parameter(name, value)

        self.gripper = Gripper(self, self.get_parameter('gripper_service').value)
        self._hold_position = None
        self._hand_position, self._hand_ok, self._hand_stamp_ns = np.zeros(3), False, 0
        self.observer = self.distance = None  # last HandoverObserver / HandoverDistance
        self._handover_path = HandoverPath(self)

        self.create_subscription(HandState, '/handover/hand_state', self._hand_cb, 1)
        self.create_subscription(HandoverObserver, '/handover/observer', lambda m: setattr(self, 'observer', m), 1)
        self.create_subscription(HandoverDistance, '/handover/distance', lambda m: setattr(self, 'distance', m), 1)
        self.get_logger().info(
            f'Handover qddot commander ready - follow_hand={bool(self.get_parameter("follow_hand").value)}')

    def _hand_cb(self, msg):
        p = np.array([msg.palm_position.x, msg.palm_position.y, msg.palm_position.z], dtype=float)
        self._hand_ok = bool(
            msg.position_valid
            and int(msg.position_source) == int(HandState.POSITION_SOURCE_MEASURED)
            and int(msg.physical_hand) != int(HandState.HAND_UNKNOWN)
            and float(msg.tracking_confidence) >= float(self.get_parameter('min_confidence').value)
            and np.isfinite(p).all())
        if self._hand_ok:
            self._hand_position[:] = p
            self._hand_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            # 12/11 night (the user: "the velocity prediction is already there, W75"): the estimator's palm velocity, for the trajectory's
            # feed-forward and the latency lead (goal_velocity_source w75)
            v = np.array([msg.palm_velocity.x, msg.palm_velocity.y, msg.palm_velocity.z], dtype=float)
            self._hand_velocity = v if (msg.velocity_valid and np.isfinite(v).all()) else np.zeros(3)

    def hand_trusted(self):
        if not self._hand_ok:
            return False

        age = (self.get_clock().now().nanoseconds - self._hand_stamp_ns) * 1e-9
        return 0.0 <= age <= float(self.get_parameter('hand_timeout_s').value)

    def fresh(self, msg):
        if msg is None:
            return False
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        return 0.0 <= age <= float(self.get_parameter('hand_timeout_s').value)

    def velocity_limit(self):
        """max_target_velocity_m_s, down to near_velocity_m_s as the palm gets closer than slow_distance_m."""
        p = lambda name: float(self.get_parameter(name).value)
        vmax = p('max_target_velocity_m_s')
        if not (self.fresh(self.distance) and self.distance.valid and np.isfinite(self.distance.distance)):
            return vmax
        near, slow = p('near_distance_m'), max(p('slow_distance_m'), p('near_distance_m') + 1e-6)
        return min(vmax, p('near_velocity_m_s') + (vmax - p('near_velocity_m_s'))
                   * float(np.clip((self.distance.distance - near) / (slow - near), 0.0, 1.0)))

    def retreating(self):
        return self.fresh(self.observer) and int(self.observer.state) == int(HandoverObserver.RETREATING)

    def desired_position(self):
        if self._hold_position is None:  # first acquisition: hold the start pose
            return self._p_ee.copy()
        if not bool(self.get_parameter('follow_hand').value):  # test: small offset from the start pose
            return self._hold_position + np.asarray(self.get_parameter('test_offset_xyz').value, dtype=float)
        if not self.hand_trusted():
            return self._p_ee.copy()

        target = self._hand_position.copy()
        target[2] += float(self.get_parameter('standoff_m').value)
        return self._step_to(target, self.max_step())

    def max_step(self):
        return float(self.get_parameter('max_target_step_m').value)

    def _step_to(self, target, max_step):
        """Virtual target never farther than max_step from the TCP (speed bound)."""
        gp = lambda n: self.get_parameter(n).value
        if (int(gp('target_filter_order')) == 5 or bool(gp('free_target'))
                or (int(gp('descent_filter_order')) == 5 and getattr(self, '_phase', None) == 'APPROACH')):
            # the trajectory / filter bounds the speed: the goal itself, not tied to the measured TCP (that loop shook the arm)
            return np.asarray(target, float).copy()
        move = target - self._p_ee
        n = float(np.linalg.norm(move))
        return self._p_ee + move * (max_step / n) if n > max_step else target.copy()

    def _start_trajectory(self, js):
        # the whole Pentagon initialisation (q_home, integrators, orientation hold, timing);
        # only the reference generator changes
        super()._start_trajectory(js)
        self._hold_position = self._current_ee_position(js).copy()
        self._path = self._handover_path
        self._approach_span = 0.0
        self.get_logger().info(f'Handover control started. Hold={self._hold_position.tolist()}')


def main(args=None):
    run_node_main(HandoverQddotCommander, args=args)


if __name__ == '__main__':
    main()
