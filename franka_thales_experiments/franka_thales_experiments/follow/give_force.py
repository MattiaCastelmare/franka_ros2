"""Robot-to-human release by force on the FR3 (10/12/2026): GiveForceMixin, a base class of HandoverManager.

The KUKA's gripper was a passive snap gripper: the give could only open it from the cameras (the person's hand still at the object,
franka_hand.hand_step). The FR3 has torque sensors in every joint and an electric gripper: here the SENSORS decide the release.

  force     libfranka's model-based estimate of the external wrench at the TCP, in the base frame (O_F_ext_hat_K, from the
            momentum-observer residual of the joint torques: De Luca & Mattone ICRA 2005, Haddadin, De Luca & Albu-Schaeffer T-RO 2017),
            published by franka_robot_state_broadcaster (external_wrench_in_base_frame); the twin publishes the contact force on the
            robot on the same topic, with a bias and noise.
  PRESENT   the arm over the open hand, still:
            1. bias    the mean force over give_bias_s: the object's weight and the estimate's own offset at this pose; from here on
                       only the change dF counts (the person's pull, or the person taking the weight).
            2. yield   admittance on the target (Hogan 1985; the brain's 100 Hz target is the admittance's position): the arm gives way
                       along dF beyond a dead band, d -> (dF - dead) / K with time constant give_adm_tau_s, at most give_adm_yield_m.
                       A pulled object moves with the hand, as a person giving lets the arm follow (Medina et al., Humanoids 2016).
            3. loosen  the first pull over give_soft_n: the Franka Hand grasps again with give_soft_force_n (less than the 40 N of
                       the grasp): the object can slide out under a firm pull even before the release (the giver lowers the grip force
                       as the receiver takes the load: Mason & MacKenzie, Exp Brain Res 2005; Chan et al., HRI 2012).
            4. release the pull over give_pull_n for give_pull_hold_s, or the receiver carrying give_share of the weight (load
                       transfer: Chan et al., IJRR 2013), or any pull over give_max_n at once: the hand opens at give_open_speed_m_s.
                       While the fingers open the arm goes on with the pull (give_follow_m_s, at most give_follow_max_m).
                       A release needs the person's palm seen within give_need_hand_m in the last give_need_hand_s (a bump on the
                       arm with no hand at the object is not a take).
            No pull: the hand gone or give_timeout_s -> home with the object, the grip force back to the grasp's.
  in flight give_in_flight: after a grasp, while the arm goes home with the object (RETURN), an empty hand held out again (a new
            reach-out after the grasp, slow for give_flight_wait_s) starts the give at once (OFFER), without going home first.
"""
import numpy as np
from geometry_msgs.msg import WrenchStamped
from rclpy.qos import qos_profile_sensor_data


class GiveForceMixin:

    def _init_give_force(self, par):
        self.gf_on = bool(par('give_force_release'))
        self.gf_sign = float(par('ext_wrench_sign'))          # +1: the force ON the robot (the twin); -1 if the estimate is the robot's
        # 24/12: the measured torques HOLD the arm (tau = g - J^T F of the hand: checked on the robot, 23/12), so their change is minus the force
        # of the hand on the tool: with +1 the arm that yields goes against the hand
        self.gf_tau_sign = float(par('give_tau_sign'))
        self.gf_lp = float(par('ext_wrench_lp_s'))
        self.gf_bias_s = float(par('give_bias_s'))
        self.gf_k, self.gf_tau = float(par('give_adm_k_n_m')), float(par('give_adm_tau_s'))
        self.gf_dead, self.gf_yield = float(par('give_adm_dead_n')), float(par('give_adm_yield_m'))
        self.gf_soft_n, self.gf_soft_force = float(par('give_soft_n')), float(par('give_soft_force_n'))
        self.gf_grasp_force = float(par('give_grasp_force_n'))   # the grip force given back when the give ends without a release
        self.gf_pull_hold = float(par('give_pull_hold_s'))
        self.gf_share, self.gf_share_min = float(par('give_share')), float(par('give_share_min_n'))
        self.gf_max = float(par('give_max_n'))
        self.gf_open_speed = float(par('give_open_speed_m_s'))
        self.gf_hand_m, self.gf_hand_s = float(par('give_need_hand_m')), float(par('give_need_hand_s'))
        self.gf_in_flight, self.gf_flight_wait = bool(par('give_in_flight')), float(par('give_flight_wait_s'))
        self.F, self.F_t, self.F_hist, self.F_empty = None, -1e9, [], None
        self.gf, self.gf_flight_t, self.gf_hand_seen_t = None, None, -1e9
        # 'torques' (22/12): the force from the joint torques, as the brain's own ext_force (the pulls of the lab were measured with it); the
        # weight is not known then (its zero is taken at PRESENT)
        topic = str(par('ext_wrench_topic'))
        self.gf_torques = topic == 'torques'
        if not self.gf_torques:
            self.create_subscription(WrenchStamped, topic, self.on_wrench, qos_profile_sensor_data)
        # 13/12/2026: a push TOWARDS the robot (a bump into the gripper, the arm leaning on it) is not a take: a force whose share
        # towards the robot's base is over give_push_reject_cos is ignored for the release (false releases of the threshold rules on
        # bumps: Ortenzi et al. T-RO 2021 review). The receiver may pull sideways, up or away (twin R2A5: the person across the
        # table pulls along -y, nearly square to the radial direction); > 1 = any direction (as before)
        self.gf_push_cos = float(par('give_push_reject_cos'))
        self.gf_loosen_approach = bool(par('give_loosen_on_approach'))
        # 13/12 night (twin R2B6 t11, R2C6 t11: a 0.45 kg bottle loosened to 15 N on a 2.3 N wobble of the arm stopping, the receiver's
        # hand still 20 cm away: it slid out, the weight gone read as 'the hand carries 100 %', opened, dropped): the grip is loosened
        # only with the receiver's palm within give_touch_m of the TCP, and never below give_soft_weight_k x the object's weight
        # (friction ~0.4 on two pads: 4 x W holds it with a margin of ~3); a pull over give_max_n releases only once it has lasted
        # give_max_hold_s (R2C6 t3: the receiver's hand arriving from 19 cm hit the object at 22 N, the hand opened on the hit, before
        # the fingers had closed on it: dropped)
        self.gf_touch_m = float(par('give_touch_m'))
        self.gf_soft_wk = float(par('give_soft_weight_k'))
        self.gf_max_hold = float(par('give_max_hold_s'))
        self.gf_hand_touch_t = -1e9
        # 14/12/2026 night (twin R2F7 t4: the receiver pulling a pen, the arm yielding 3 cm, the force under the thresholds while the hand
        # moved 10 cm with it: 'the hand went away with no pull', the grip back to 40 N and home, a tug of war at 239 N. R2F8 t11: the
        # receiver's hand REACHING for the bottle moved 10 cm from where it was: 'gone', the robot took it away twice): the arm having
        # followed a pull give_yield_release_m releases (the giver lets go once the receiver has moved it: Medina et al. 2016);
        # 'gone' is the palm farther from the TCP by give_leave_m, never after a pull (then it is a take: released)
        self.gf_yield_rel = float(par('give_yield_release_m'))
        self.gf_lift_m = float(par('give_lift_m'))
        self.gf_down_cos = float(par('give_down_reject_cos'))
        # 22/12/2026 (lab, 14 gives, 11 real pulls: 7 of them within 37 deg of straight down, all lost by the rule above): with the receiver's
        # palm at the gripper (give_touch_m) a pull down is a take
        self.gf_down_touch = bool(par('give_down_if_touch'))
        # 24/12/2026 (the user: "while I pull, the robot comes slowly towards me, as a person would, not too much, so that the gripper has the
        # time to open"): the decision to release stopped the arm where it was until the fingers were 1 cm apart (up to 0.6 s of a hand
        # pulling on a still arm). The arm now keeps going along the pull at give_follow_m_s while they open, give_follow_max_m at most, and
        # stops once nothing pulls it (0: it stops, as before). The yield before the decision is the admittance's (give_adm_*)
        self.gf_follow_v, self.gf_follow_max = float(par('give_follow_m_s')), float(par('give_follow_max_m'))
        # 24/12/2026 (twin R5VID t2: a bottle grasped from the side, the TCP over the hand and the wrist still turning it upright: PRESENT, the
        # torques of the turn read as a 9 N pull: opened, the bottle fell): PRESENT only once no joint moves faster than this (0: not asked)
        self.give_still_v = float(par('give_still_rad_s'))
        # the twin's Franka Hand (no franka_gripper action servers in the lockstep): grip force / opening speed on this topic, then the
        # gripper service closes / opens; '' = the Franka Hand's grasp / move actions (the real robot)
        from std_msgs.msg import Float64MultiArray
        self._F64 = Float64MultiArray
        ft = str(par('gripper_force_topic'))
        self.gf_force_pub = self.create_publisher(Float64MultiArray, ft, 10) if ft else None
        self.gf_grasp_cli = self.gf_move_cli = None
        ns = str(par('gripper_action_ns'))
        try:   # the Franka Hand's own actions: a grasp with a chosen force, an opening at a chosen speed
            from rclpy.action import ActionClient
            from franka_msgs.action import Grasp, Move
            self.GraspAction, self.MoveAction = Grasp, Move
            self.gf_grasp_cli = ActionClient(self, Grasp, ns + '/grasp')
            self.gf_move_cli = ActionClient(self, Move, ns + '/move')
        except ImportError:
            self.get_logger().warn('franka_msgs actions not available: the give opens through the gripper service only')

    # -- the force
    def on_wrench(self, msg):
        now = self.now()
        f = self.gf_sign * np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z], float)
        if self.F is None or now - self.F_t > 0.5:
            self.F = f
        else:
            self.F = self.F + (1.0 - np.exp(-max(now - self.F_t, 0.0) / max(self.gf_lp, 1e-4))) * (f - self.F)
        self.F_t = now
        self.F_hist.append((now, self.F.copy()))
        if len(self.F_hist) > 4000 or (self.F_hist and now - self.F_hist[0][0] > 2.0):
            self.F_hist = [x for x in self.F_hist if now - x[0] <= 2.0]
        # the force with the hand open and still at home: the zero of the object's weight (see gf_start)
        if self.phase == 'HOME' and not getattr(self, 'hand_closed_cmd', False) and now - self.phase_t > 1.0:
            self.F_empty = self.F.copy() if self.F_empty is None else self.F_empty + 0.02 * (self.F - self.F_empty)

    def gf_from_torques(self, now):
        """ext_wrench_topic 'torques': the force of this cycle from the joint torques since the zero of PRESENT."""
        if self.tau is None or self.tau0 is None:
            return
        f = getattr(self, 'gf_tau_sign', 1.0) * self.ext_force()
        self.F = f if self.F is None or now - self.F_t > 0.5 else self.F + (1.0 - np.exp(-max(now - self.F_t, 0.0) / max(self.gf_lp, 1e-4))) * (f - self.F)
        self.F_t = now
        self.F_hist = [x for x in self.F_hist if now - x[0] <= 2.0] + [(now, self.F.copy())]

    def force_fresh(self, now):
        return self.F is not None and now - self.F_t <= 0.3

    # -- the Franka Hand
    def gf_regrasp(self, force, why):
        """The fingers grasp again where they are with force N (loosen or tighten the grip)."""
        w = getattr(self, 'hand_width', None)
        if self.gf_force_pub is not None:
            self.gf_force_pub.publish(self._F64(data=[float(force), 0.02]))
            self.get_logger().info(f'Franka Hand: grip force {force:.0f} N ({why})')
            return True
        if self.gf_grasp_cli is None or w is None or not self.gf_grasp_cli.server_is_ready():
            self.get_logger().warn(f'grip force {force:.0f} N not set (no Franka Hand grasp action): {why}', throttle_duration_sec=2.0)
            return False
        g = self.GraspAction.Goal()
        g.width, g.speed, g.force = float(w), 0.02, float(force)
        g.epsilon.inner, g.epsilon.outer = 0.01, 0.01
        self.gf_grasp_cli.send_goal_async(g)
        self.get_logger().info(f'Franka Hand: grip force {force:.0f} N ({why})')
        return True

    def gf_open(self, why):
        """Open the hand at give_open_speed_m_s (the gripper service as fall-back, at its own speed)."""
        if self.gf_force_pub is not None:
            self.gf_force_pub.publish(self._F64(data=[float(self.gf_soft_force or self.gf_grasp_force), float(self.gf_open_speed)]))
            self.hand_cmd(False, why)
            return
        if self.gf_move_cli is not None and self.gf_move_cli.server_is_ready():
            g = self.MoveAction.Goal()
            g.width, g.speed = 0.08, float(self.gf_open_speed)
            self.gf_move_cli.send_goal_async(g)
            self.hand_closed_cmd, self.hand_cmd_t, self.hand_moving_t = False, self.now(), self.now()
            self.get_logger().info(f'Franka Hand: open at {self.gf_open_speed:.2f} m/s ({why})')
        else:
            self.hand_cmd(False, why)

    # -- PRESENT
    def gf_start(self, now):
        """The arm still over the hand: a new give by force (the bias is measured over the next give_bias_s)."""
        self.gf = {'t0': now, 'F0': None, 'W': None, 'd': np.zeros(3), 'last': now, 'soft': False, 'pull_t': None, 'share_t': None,
                   'open_t': None, 'peak': 0.0, 'p0': None if self.give_goal_p is None else self.give_goal_p.copy(), 'w_open': None}

    def arm_still(self, now, win=0.2, wait=3.0):
        """OFFER, the TCP over the hand: every joint under give_still_rad_s over the last win s (or waited for wait s). Called every cycle."""
        if getattr(self, 'give_still_v', 0.0) <= 0.0 or self.q is None:
            return True
        H = [x for x in getattr(self, 'still_q', []) if now - x[0] <= win + 0.05] + [(now, np.array(self.q, float))]
        self.still_q = H
        if now - getattr(self, 'still_call_t', -1e9) > 0.5:                   # a new wait
            self.still_t0 = now
        self.still_call_t = now
        if now - self.still_t0 >= wait:
            self.get_logger().warn(f'give: the arm still moving after {wait:.0f} s over the hand: presented anyway', throttle_duration_sec=2.0)
            return True
        span = now - H[0][0]
        return span >= 0.75 * win and float(np.max(np.abs(H[-1][1] - H[0][1]))) / span < self.give_still_v

    def gf_hand_near(self, now):
        palm = getattr(self, 'palm_raw', None)
        if palm is not None and self.hand_fresh(now) and float(np.linalg.norm(palm - self.p_t)) <= self.gf_hand_m:
            self.gf_hand_seen_t = now
        return self.gf_hand_m <= 0.0 or now - self.gf_hand_seen_t <= self.gf_hand_s

    def gf_hand_touch(self, now):
        """The receiver's palm seen within give_touch_m of the TCP in the last 0.5 s (<= 0: always)."""
        palm = getattr(self, 'palm_raw', None)
        if palm is not None and self.hand_fresh(now) and float(np.linalg.norm(palm - self.p_t)) <= self.gf_touch_m:
            self.gf_hand_touch_t = now
        return self.gf_touch_m <= 0.0 or now - self.gf_hand_touch_t <= 0.5

    def gf_soft_grip(self, g):
        """The loosened grip force: give_soft_force_n, at least give_soft_weight_k x the object's weight."""
        W = g.get('W') if g is not None else None
        k = self.gf_soft_wk * float(np.linalg.norm(W)) if W is not None and W[2] < 0.0 else 0.0   # a weight reads down
        # 14/12 (R2L7 t21: the palm pressing the can up read as a 40 N 'weight', 4 x 40 = 160 N asked): never over the grasp's force
        return min(max(self.gf_soft_force, k), self.gf_grasp_force)

    def gf_end(self, now, phase, why):
        """The give ends without a release: the grip force back, the phase asked."""
        g = self.gf
        if g is not None and g['soft'] and g['open_t'] is None:
            self.gf_regrasp(self.gf_grasp_force, 'the give ended without a release')
        self.gf = None
        self.set_phase(phase, why)

    def gf_above(self, p):
        """p, not under the lowest TCP allowed."""
        p = np.asarray(p, float).copy()
        p[2] = max(p[2], self.min_tcp_z)
        return p

    def gf_follow_pull(self, now, g):
        """The fingers opening: the arm goes on along the pull that released (give_follow_m_s), while something still pulls it."""
        v, dt = getattr(self, 'gf_follow_v', 0.0), float(np.clip(now - g['last'], 0.0, 0.05))
        g['last'] = now
        if v <= 0.0 or g.get('dir') is None or g['F0'] is None:
            return
        pull = float((self.F - g['F0']) @ g['dir']) if self.force_fresh(now) else 0.0
        if pull < self.gf_dead:                                               # the object gone from the fingers: the arm stops there
            g['dir'] = None
            return
        step = min(v * dt, self.gf_follow_max - g.get('followed', 0.0))
        if step > 0.0:
            g['d'], g['followed'] = g['d'] + step * g['dir'], g.get('followed', 0.0) + step

    def gf_present_goal(self, now, home_p, home_R):
        """PRESENT with the force release (see the module docstring): the target, and the phase changes."""
        g = self.gf
        if g is None or g['p0'] is None:
            self.gf_start(now)
            g = self.gf
            if g['p0'] is None:
                g['p0'] = self.p_t.copy()
        p0 = g['p0']
        if getattr(self, 'gf_torques', False):
            self.gf_from_torques(now)
        hand_near = self.gf_hand_near(now)
        # 13/12 give_loosen_on_approach: the receiver's hand coming (observer APPROACHING) loosens the grip before the pull, as a
        # giver adapts the grip to the receiver's reach (Controzzi et al., Exp Brain Res 2018)
        if (getattr(self, 'gf_loosen_approach', False) and not g['soft'] and self.gf_soft_force > 0.0
                and self.observer_state(now) == 'APPROACHING' and self.gf_hand_touch(now)):
            self.gf_regrasp(self.gf_soft_grip(g), 'the receiver\'s hand is coming: loosened')
            g['soft'] = True
        # opened: RELEASED once the fingers have moved 1 cm apart (or 0.6 s), the arm where it gave (or going on with the pull)
        if g['open_t'] is not None:
            self.gf_follow_pull(now, g)
            w = getattr(self, 'hand_width', None)
            if (w is not None and g['w_open'] is not None and w - g['w_open'] >= 0.01) or now - g['open_t'] >= 0.6:
                self.give_goal_p = self.gf_above(p0 + g['d'])
                self.give_peak = g['peak']
                self.give_failed_t = -1e9
                why = g.get('why', 'pulled')
                self.gf = None
                self.set_phase('RELEASED', f'released by force ({why})')
                return self.give_goal_p, home_R
            return self.gf_above(p0 + g['d']), home_R
        if not self.force_fresh(now):
            self.get_logger().warn('give: no external force estimate (ext_wrench_topic): no release by force', throttle_duration_sec=2.0)
        # the bias: the object's weight and the estimate's offset here
        if g['F0'] is None:
            if now - g['t0'] >= self.gf_bias_s and self.force_fresh(now):
                fs = [f for t, f in self.F_hist if t >= g['t0']]
                g['F0'] = np.mean(fs, axis=0) if fs else self.F.copy()
                if self.F_empty is not None:
                    W = g['F0'] - self.F_empty
                    # 14/12/2026 (twin R2L7 t21: a 12 cm can held 8 cm over the palm stood on it: the zero read 40 N UP, the palm's push;
                    # the hand withdrawn later, the support gone read as a pull: released, the can fell): the object resting on the palm
                    # at the zero -> up give_lift_m and a new zero (twice at most)
                    # once, with the palm still (R2M5 t16: the receiver's hand reaching under a cup pushed it up, lifted twice away from
                    # it, released 12 cm over it: dropped); a palm coming up under the object is the receiver taking its weight
                    still_ = getattr(self, 'palm_v', None) is None or float(np.linalg.norm(self.palm_v)) < 0.05
                    if (W[2] > 2.0 and W[2] > 0.5 * float(np.linalg.norm(W)) and g.get('lifts', 0) < 1 and still_
                            and getattr(self, 'gf_lift_m', 0.0) > 0.0):
                        g['lifts'] = g.get('lifts', 0) + 1
                        g['p0'] = g['p0'] + np.array([0.0, 0.0, self.gf_lift_m])
                        g['t0'], g['F0'] = now + 0.3, None                 # the new zero once the arm is up (3 cm in ~0.3 s)
                        self.get_logger().info(f'give: the object rests on the palm ({W[2]:.1f} N up at the zero): up {100 * self.gf_lift_m:.0f} cm, '
                                               f'a new zero')
                        return g['p0'], home_R
                    g['W'] = W if float(np.linalg.norm(W)) >= self.gf_share_min else None
                    if W[2] > 0.5 * float(np.linalg.norm(W)) and float(np.linalg.norm(W)) >= 2.0:
                        self.get_logger().warn(f'give: the object\'s weight reads UP ({np.round(W, 1).tolist()} N): ext_wrench_sign wrong?')
                self.get_logger().info(f'give: force zero {np.round(g["F0"], 1).tolist()} N, weight '
                                       + (f'{float(np.linalg.norm(g["W"])):.1f} N' if g['W'] is not None else 'not known / light'))
            return p0, home_R
        dF = self.F - g['F0'] if self.force_fresh(now) else np.zeros(3)
        f = float(np.linalg.norm(dF))
        g['peak'] = max(g['peak'], f)
        # admittance: the arm gives way along the pull
        dt = float(np.clip(now - g['last'], 0.0, 0.05))
        g['last'] = now
        if self.gf_yield > 0.0 and self.gf_k > 0.0:
            e = dF * max(0.0, 1.0 - self.gf_dead / f) if f > 1e-6 else np.zeros(3)
            dstar = e / self.gf_k
            n = float(np.linalg.norm(dstar))
            if n > self.gf_yield:
                dstar *= self.gf_yield / n
            g['d'] = g['d'] + (1.0 - np.exp(-dt / max(self.gf_tau, 1e-3))) * (dstar - g['d'])
        goal = p0 + g['d']
        goal[2] = max(goal[2], self.min_tcp_z)
        # loosen the grip at the first pull
        if not g['soft'] and self.gf_soft_force > 0.0 and f >= self.gf_soft_n and self.gf_hand_touch(now):
            self.gf_regrasp(self.gf_soft_grip(g), f'pull {f:.1f} N: loosened')
            g['soft'] = True
        # the release
        f_rel = f
        if self.gf_push_cos <= 1.0 and f > 1e-6:
            out = np.r_[p0[:2], 0.0] / max(float(np.linalg.norm(p0[:2])), 1e-6)       # away from the robot's base
            if -float(dF @ out) / f >= self.gf_push_cos:
                f_rel = 0.0                                                            # pushed towards the robot: not a take
        # 14/12 (R2L7 t21): a force (nearly) straight down is a push on the object or a support taken away, not a take
        if (self.gf_down_cos <= 1.0 and f > 1e-6 and -float(dF[2]) / f >= self.gf_down_cos
                and not (getattr(self, 'gf_down_touch', False) and self.gf_hand_touch(now))):
            f_rel = 0.0
        g['pull_t'] = (g['pull_t'] or now) if f_rel >= self.give_pull else None
        share = None
        if g['W'] is not None:
            Wn = float(np.linalg.norm(g['W']))
            share = float(-(dF @ g['W']) / (Wn * Wn))   # 1 = the receiver carries all of the weight
        # 14/12 (twin R2L5 t22: a bottle sliding in the grip came to rest on a palm being withdrawn: 'the hand carries 100 %', released,
        # it fell): carrying the weight counts with the palm still (under 0.08 m/s)
        still_ = getattr(self, 'palm_v', None) is None or float(np.linalg.norm(self.palm_v)) < 0.08
        # (R2N5 / R2N8 t21: a can sliding out of the grip, the receiver's palm 20 cm away: a weight lost with no palm at it is a slip)
        g['share_t'] = (g['share_t'] or now) if share is not None and share >= self.gf_share and still_ and self.gf_hand_touch(now) else None
        g['max_t'] = (g.get('max_t') or now) if f_rel >= self.gf_max else None
        why = None
        yld = float(np.linalg.norm(g['d']))
        if g['max_t'] is not None and now - g['max_t'] >= self.gf_max_hold:
            why = f'pull {f:.1f} N over {self.gf_max:.0f} N'
        elif g['pull_t'] is not None and now - g['pull_t'] >= self.gf_pull_hold:
            why = f'pull {f:.1f} N for {1000 * (now - g["pull_t"]):.0f} ms'
        elif g['share_t'] is not None and now - g['share_t'] >= 0.15:
            why = f'the hand carries {100 * share:.0f} % of the weight'
        elif self.gf_yield_rel > 0.0 and yld >= self.gf_yield_rel and f_rel >= self.gf_dead:
            why = f'the arm followed the pull {100 * yld:.1f} cm'
        if why is not None and not hand_near and g['max_t'] is None:
            self.get_logger().warn(f'give: {why} but no hand at the object: not released', throttle_duration_sec=1.0)
            why = None
        if why is not None:
            g['dir'] = dF / f if f >= self.gf_dead else None                      # the arm goes on this way while the fingers open
            g['open_t'], g['why'], g['w_open'] = now, why + f', peak {g["peak"]:.1f} N, yield {100 * float(np.linalg.norm(g["d"])):.1f} cm', \
                getattr(self, 'hand_width', None)
            self.get_logger().info(f'give: release ({g["why"]}, {now - g["t0"]:.2f} s after PRESENT)')
            self.gf_open('give: ' + why)
            return goal, home_R
        self.get_logger().info(f'give PRESENT: dF {np.round(dF, 1).tolist()} N |{f:.1f}|, share '
                               + (f'{share:.2f}' if share is not None else '-') + f', yield {100 * float(np.linalg.norm(g["d"])):.1f} cm',
                               throttle_duration_sec=0.5)
        # no pull: the hand moved and stopped elsewhere -> over it again; gone or timeout -> home with the object
        fresh = self.hand_fresh(now) and self.palm is not None
        pulled = g['peak'] >= self.give_pull                                  # the receiver has pulled: never 'gone', never elsewhere
        if g.get('palm_d0') is None and fresh:
            g['palm_d0'] = float(np.linalg.norm(self.palm - p0))
        away = (float(np.linalg.norm(self.palm - p0)) - g['palm_d0']) if fresh and g.get('palm_d0') is not None else 0.0
        if fresh and pulled and away > self.give_leave and hand_near:
            g['open_t'], g['why'], g['w_open'] = now, f'the hand went away pulling it, peak {g["peak"]:.1f} N, yield {100 * yld:.1f} cm', \
                getattr(self, 'hand_width', None)
            self.get_logger().info(f'give: release ({g["why"]}, {now - g["t0"]:.2f} s after PRESENT)')
            self.gf_open('give: the hand went away pulling it')
            return goal, home_R
        if fresh and self.give_palm0 is not None and f < self.gf_soft_n and not pulled and away > -0.02:
            dm = float(np.linalg.norm(self.palm - self.give_palm0))
            still = self.palm_v is None or float(np.linalg.norm(self.palm_v)) < 0.05
            if self.give_move_m < dm <= self.give_leave and still:
                self.give_moved_t = getattr(self, 'give_moved_t', None) or now
                if now - self.give_moved_t >= self.give_move_s:
                    self.give_moved_t, self.give_still_t = None, None
                    self.gf_end(now, 'OFFER', f'the hand moved {100 * dm:.0f} cm and stopped there: over it again')
                    return goal, home_R
            else:
                self.give_moved_t = None
        gone = ((fresh and self.give_palm0 is not None and away > self.give_leave) or (not fresh and now - self.hand_t > 1.0))
        if now - self.phase_t > self.give_timeout and f_rel >= self.give_pull and hand_near:
            # never take the object back from a hand that holds it (a tug of war): the timeout with a pull on it releases
            g['open_t'], g['why'], g['w_open'] = now, f'give timeout with a pull of {f:.1f} N on it', getattr(self, 'hand_width', None)
            self.get_logger().info(f'give: release ({g["why"]})')
            self.gf_open('give: timeout with a pull on it')
            return goal, home_R
        if (gone and f < self.gf_soft_n and not pulled) or now - self.phase_t > self.give_timeout:
            self.get_logger().warn('give: ' + ('the hand went away' if gone else 'timeout') + ' with no pull: not given, back home holding it')
            self.gf_end(now, 'RETURN', 'hand gone, the object still in the gripper' if gone else 'give timeout, the object still in the gripper')
            return home_p, home_R
        return goal, home_R

    # -- the give in flight
    def flight_give(self, now):
        """RETURN after a grasp with the object in the hand: an empty hand held out again starts the give at once. True if started."""
        if not (self.gf_in_flight and self.phase == 'RETURN' and getattr(self, 'just_grasped', False)
                and getattr(self, 'gripper_active', False) and self.hand_holds(now) is True):
            self.gf_flight_t = None
            return False
        grip_t = getattr(self, 'grip_t', -1e9)
        fresh = self.hand_fresh(now) and self.palm is not None
        ok = (fresh and float(np.linalg.norm(self.palm[:2])) <= self.give_reach and self.palm[2] >= self.give_min_z
              and self.reach_out_t > grip_t + 0.3                                  # held out again after the grasp
              and (self.palm_v is None or float(np.linalg.norm(self.palm_v)) < 0.15)
              and not self.hand_busy(now, self.p_t - np.array([0.0, 0.0, 0.07])))
        self.gf_flight_t = (self.gf_flight_t or now) if ok else None
        if self.gf_flight_t is None or now - self.gf_flight_t < self.gf_flight_wait:
            return False
        self.gf_flight_t = None
        self.just_grasped, self.grasp_on, self.give_on, self.holding = False, False, True, True
        self.give_verified, self.give_check_t0, self.given_empty = True, None, False
        self.give_offer_t, self.give_in_reach_t, self.give_goal_p, self.give_still_t, self.give_palm_ok = now, None, None, None, None
        self.get_logger().info('give in flight: an empty hand held out again while returning with the object')
        self.set_phase('OFFER', 'an empty hand reaching out (in flight)')
        return True
