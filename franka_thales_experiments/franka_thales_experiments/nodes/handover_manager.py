"""handover_manager: the hand-over state machine (FR3 with the Franka Hand).

HOME -> CONFIRM (a hand held out with an object: a small move towards it) -> FOLLOW (pregrasp over the hand) or
back HOME (false alarm); then the grasp cycle (follow/grasp_cycle.py) and the give. A hand taken back -> HOLD,
then HOME. The inputs are filtered (One Euro palm, object evidence, presence hysteresis) and the target follows
each phase's goal through a damped filter and a rate-limited slerp, so nothing jumps; ruckig_follower makes it
joint motion. Output: /handover/tcp_target, /handover/grasp_phase ('PHASE|reason').
The parts are mixins in follow/: params, perception, release, targets, grasp_cycle, gesture, world_state, common.
Here: ROS wiring, set_phase, on_command and step."""

from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
import numpy as np
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64MultiArray, Int8, Int32, String
from franka_thales_experiments.utils.ros_utils import run_node
from franka_thales_experiments.utils.urdf_chain import so3_log
from franka_thales_msgs.msg import GraspPose, HandObjectState, HandoverObserver, HandState
from franka_thales_experiments.follow.params import ParamsMixin
from franka_thales_experiments.follow.perception import PerceptionMixin
from franka_thales_experiments.follow.release import ReleaseMixin
from franka_thales_experiments.follow.targets import TargetMixin
from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
from franka_thales_experiments.follow.gesture import GestureMixin
from franka_thales_experiments.follow.inspect import InspectMixin
from franka_thales_experiments.follow.world_state import WorldStateMixin
from franka_thales_experiments.follow.franka_hand import FrankaHandMixin
from franka_thales_experiments.follow.give_force import GiveForceMixin
from franka_thales_experiments.utils.params import yaml_params


def grasp_floor(self):
    """The lowest target height while following or grasping. 22/12/2026 (twin, the user's lab offers): min_tcp_z_m (18 cm) also stopped the
    descents, the gripper 1-2 cm over every grasp point under it (stand at 16.9 cm: closed empty; cards at 15.7 cm: never closed).
    grasp_under_min_z: in the grasp phases only target_floor_m holds, as the comment of the floor above says."""
    if self.grasp_under_min_z and self.phase in ('DESCEND', 'PUSH', 'GRIP'):
        return self.target_floor
    return self.min_tcp_z


class HandoverManager(GiveForceMixin, FrankaHandMixin, WorldStateMixin, ParamsMixin, PerceptionMixin, ReleaseMixin, TargetMixin, GraspCycleMixin, GestureMixin, InspectMixin, Node):

    def __init__(self):
        super().__init__('handover_manager')
        par = yaml_params(self, 'handover_manager')
        self._init_hand(par)
        self._init_hold(par)
        self._init_motion(par)
        self._init_robot(par)
        self._init_state(par)
        self._init_franka_hand(par)   # FR3: the Franka Hand read and commanded here (no gripper_state node)
        self._init_give_force(par)    # 10/12: FR3 give released by the external force (follow/give_force.py)

        self.create_subscription(JointState, str(par('joint_states_topic')), self.on_js, 1)   # FR3: /NS_1/joint_states
        self.create_subscription(HandState, '/handover/hand_state', self.on_hand, 10)
        self.create_subscription(HandObjectState, '/handover/hand_object', self.on_object, 10)
        self.create_subscription(GraspPose, '/handover/grasp_pose', self.on_grasp, 10)
        self.create_subscription(PointStamped, '/handover/d405_hand', self.on_d405_hand, 10)
        # 25/11: the obstacle distances of obstacle_distance, for the gesture's anti-collision (follow/gesture.on_link_distances)
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from franka_thales_msgs.msg import MultiLinkDistance
        self.create_subscription(MultiLinkDistance, '/cbf/per_link_distances', self.on_link_distances,
                                 QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Int8, '/handover/d405_hold', self.on_hold, 10)
        self.create_subscription(Bool, '/handover/gripper_open_seen', self.on_fingers, 10)
        self.create_subscription(PointStamped, '/handover/d405_object', self.on_d405_object, 10)
        self.create_subscription(HandObjectState, '/handover/d455_object', self.on_d455_object, 10)
        self.create_subscription(Int8, '/handover/d455_hold', self.on_d455_hold, 10)
        # 22/11: d455_object's run of D455 frames with the hand class hand_holding >= its look_holding (a LOOK trigger, see release.py)
        self.create_subscription(Int8, '/handover/d455_holding_run', self.on_d455_holding_run, 10)
        # /handover/command switches the behaviour: follow | grasp | grasp_off | give | stop | home | gesture ...
        # enabled false (lab_voice.sh): the arm waits at home until the first follow / grasp / give.
        self.enabled = bool(par('enabled'))
        self.frozen = None  # the pose held after 'stop'
        self.create_subscription(String, '/handover/command', self.on_command, 10)
        # 25/11: the person's shoulders / nose from the tracker's gesture string (gesture 3D in the person's own axes), last 2 s
        self.body_hist = []
        self.create_subscription(String, '/handover/gesture', self.on_body, 10)
        self.create_subscription(String, '/handover/inspect_target', self.on_inspect_target, 10)   # 27/11: follow/inspect.py
        self.pub = self.create_publisher(PoseStamped, '/handover/tcp_target', 1)
        # The target's own velocity, same stamp as the pose: ruckig_follower use_target_twist feeds it forward instead of
        # differentiating the poses.
        self.twist_pub = self.create_publisher(TwistStamped, '/handover/tcp_target_twist', 1)
        self.phase_pub = self.create_publisher(String, '/handover/grasp_phase', 10)
        # Do not start a grasp until the Franka Hand has opened.
        self.say_pub, self.rearm_said_t = self.create_publisher(String, '/voice/say', 10), -1e9
        # 20/11: bag replays (grasp node replay_arm_gate): the last D405 frame left out, the D405 showing the recorded arm's view
        self.create_subscription(Bool, '/handover/d405_replay_gated', lambda m: setattr(self, 'd405_gated_t', self.now()) if m.data else None, 5)
        # The gripper's state for the voice node, 10 Hz: armed | holding | empty (fired, object given) | closed (unknown).
        self.given_empty = False
        self.gstate_pub = self.create_publisher(String, '/handover/gripper_state', 10)
        # 24/11 evening: the ONE world state from the sensors (follow/world_state.py, docs/STATE_MACHINE.md)
        self.world_init()
        self.world_pub = self.create_publisher(String, '/handover/world_state', 10)
        self.create_timer(0.1, self.publish_gripper_state)
        self.check_pub = self.create_publisher(Bool, '/handover/gripper_check', 5)  # 12/11: the D405 on the gripper before a give
        self.result_pub = self.create_publisher(String, '/handover/grasp_result', 5)
        # 1/12: the observer's interaction state (perception.offered)
        self.create_subscription(HandoverObserver, '/handover/observer', self.on_observer, 10)
        # 1/12: the fraction of the D405 view covered (gripper_state), for covered_held
        self.create_subscription(Float32, '/handover/gripper_covered', lambda m: setattr(self, 'cov_hist', [x for x in getattr(self, 'cov_hist', []) if self.now() - x[0] <= 6.0] + [(self.now(), float(m.data))]), 10)
        self.create_subscription(Int8, '/handover/d455_gripper_object', lambda m: setattr(self, 'g455_hist', [x for x in getattr(self, 'g455_hist', [])
                                 if self.now() - x[0] <= 6.0] + [(self.now(), int(m.data))]), 10)   # 19/11: the D455 on the gripper (grasp_verdict)  # 19/11: 'held' / 'missed' after a grasp (the voice says it)
        self.create_subscription(Int32, '/handover/gripper_object_px', lambda m: self.grip_px.append((self.now(), int(m.data))), 10)
        # 20/11: the gripper's state from the two cameras (nodes/gripper_state.py): armed / fired and an object in it, every D405 frame
        self.create_subscription(Float32MultiArray, '/handover/gripper_belief', self.on_belief, 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, '/handover/follow_debug', 5)  # palm, view offset, z offset, far, goal, is_still
        # The view offset measured against the raw palm of the same frame (the filtered one lags by speed x delay).
        self.offset_raw = bool(par('view_offset_from_raw_palm'))
        self.reach_req = self.reach_res = None
        import threading
        import os as _os
        # 10/12/2026 twin lockstep (grasp_sim/lockstep_site/lockstep.py): the reachability in the step (targets.clamp_reach)
        self.lockstep = _os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1'
        if not self.lockstep:
            threading.Thread(target=self.reach_worker, daemon=True).start()
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info('handover_manager ready: HOME')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_phase(self, phase, reason=''):
        if phase == 'HOME':
            self.touch_shift = np.zeros(3)   # 10/12: the rim-touch shift (grasp_cycle) is per offer
        if phase != self.phase:
            if phase == 'OFFER' and self.phase != 'SHAKE':   # 22/11: the give resumed after a "no" is the same give
                self.give_start_t = self.now()   # 20/11: an object leaving the gripper from here on is this give's (taken_now)
            if phase == 'CONFIRM' and self.grip_model:
                self.grip.reset()
            if phase != 'FOLLOW':
                self.low_hold = False
            if phase == 'CONFIRM' and self.phase not in ('CONFIRM', 'FOLLOW'):
                self.approach_t = self.now()  # the start of an approach (see step: approach_omega)
            if phase == 'FOLLOW' and self.phase == 'CONFIRM' and self.palm_raw is not None:
                self.take_spot = self.palm_raw.copy()  # where the hand was when the object was confirmed in it
            if phase == 'CONFIRM' and self.gc_on:
                self.gc.reset()
            if phase == 'CONFIRM' and getattr(self, 'early_yaw_turns', 0) > 0:
                self._ey_keep, self._ey_n, self._ey = None, 0, 0.0   # 21/12: early yaw per offer
            # 14/12/2026 (twin R2L7 t21, R2M7 t6 / t21: a 12 cm can, a hammer given 8 cm over the palm stood on it, the zero of the force
            # wrong, the give released at once): how far the object reaches under the TCP = the TCP over the palm it was taken from
            if phase == 'GRIP':
                fresh_ = self.palm_raw is not None and self.hand_fresh(self.now())
                self.obj_below = float(np.clip(self.p_t[2] - self.palm_raw[2], 0.0, 0.25)) if fresh_ else None
                self.grasp = None
            if phase == 'RETURN' and self.grip_model and self.phase in ('FOLLOW', 'HOLD'):
                self.grip.end_hold()
            # give_after_grasp: back home with the object, then the give; after the release, back to grasping. Off by default.
            if self.give_after_grasp:
                if phase == 'LIFT':
                    # A grasp was tried; WHAT is in the gripper only the world state says (the flags count only with no estimator).
                    self.just_grasped, self.holding, self.given_empty = True, True, False
                    self.give_verified, self.give_check_t0 = False, None
                elif phase == 'HOME' and self.phase == 'RETURN' and self.give_on and self.gave:
                    self.gave, self.give_on = False, False
                    self.grasp_on = self.base_task == 'grasp'
                    self.get_logger().info('object given: ' + ('grasping again' if self.grasp_on else 'following again'))
                if phase == 'RELEASED':
                    self.gave, self.holding, self.given_empty = True, False, True
                    self.give_verified, self.give_check_t0 = False, None
                    # The same cool-down after a give as after a grasp (the gripper fired, not re-armed).
                    self.done_t = self.now()
            if phase in ('CONFIRM', 'FOLLOW') and self.phase not in ('CONFIRM', 'FOLLOW'):
                self.band_hold = None  # 13/11: the follow point's dead band starts again at each approach
            if phase == 'CONFIRM':
                self.view_n = 0
                if self.palm is not None and self.prior_radial != 0.0:
                    r = self.palm[:2] / max(float(np.linalg.norm(self.palm[:2])), 1e-6)
                    tg = np.array([-r[1], r[0]])
                    pr, pt = self.prior if self.prior is not None else (self.prior_radial, 0.0)
                    self.view_off = pr * r + pt * tg
            if phase == 'FOLLOW' and self.phase != 'DESCEND':
                self.hold_score, self.hold_zero_t, self.hold_neg, self.hold_out_t = 1.0, None, False, None
                self.empty_run, self.latched, self.anchor, self.left_seen = 0, False, None, False
                # Following again needs fresh evidence of the object in the hand; a spot remembered at a past release is forgotten.
                self.leave_hist = []
                if self.clear_spot_on_follow:
                    self.left_obj = None
            self.get_logger().info(f'{self.phase} -> {phase}' + (f' ({reason})' if reason else ''))
            self.phase, self.phase_t, self.reason = phase, self.now(), reason
            self.phase_pub.publish(String(data=f'{phase}|{reason}'))

    def decide_give_after_grasp(self, now):
        """24/11 evening: home after a grasp: the give starts ONLY with the gripper closed with the object (the world state); closed and
        empty or still armed: no give; unknown / not settled yet: the decision waits (it is taken as soon as the state is known).
        174508 (banana) and 175418 (cup): the old rule gave on 'a grasp was done', the sensors saying empty."""
        if not (self.give_after_grasp and self.just_grasped and self.grasp_on and self.phase == 'HOME'):
            return
        g = self.world['gripper'] if getattr(self, 'world_seen_belief', False) else ('closed_object' if self.holding and not self.given_empty else 'closed_empty')
        if g == 'closed_object':
            self.just_grasped, self.grasp_on, self.give_on = False, False, True
            self.get_logger().info('world state: gripper closed with the object: give to an empty hand')
        elif g in ('closed_empty', 'armed'):
            self.just_grasped = False
            self.get_logger().warn(f'world state: gripper {g} after the grasp: no give, nothing in the gripper')
        else:
            self.get_logger().info('world state: gripper unknown after the grasp: the give decision waits', throttle_duration_sec=2.0)

    def gripper_state(self, now):
        b = self.belief(now) if hasattr(self, 'belief') else None
        if b is not None:   # 20/11: the gripper state from the cameras (nodes/gripper_state.py)
            return 'armed' if b[1] == 1 else ('holding' if b[2] == 1 else 'empty')
        # armed_sure is measured at home; once seen armed the gripper stays armed until it fires or is seen closed.
        if self.armed_sure(now):
            self.armed_known = True
        if (self.rearm_wait or self.holding or self.given_empty or self.phase in ('GRIP', 'LIFT')
                or (self.phase in ('HOME', 'STOP') and self.gripper_open(now) is False)):   # 18/11: STOP too (160206)
            self.armed_known = False
        if getattr(self, 'armed_known', False) and not self.rearm_wait:
            return 'armed'
        if self.holding:
            return 'holding'
        return 'empty' if self.given_empty else 'closed'

    def publish_gripper_state(self):
        now = self.now()
        if self.given_empty and self.armed_sure(now):
            self.given_empty = False  # re-armed: nothing left of the last give
        self.gstate_pub.publish(String(data=self.gripper_state(now)))

    def say_rearm(self, force=False):
        """'The gripper is closed. Please wait.' on the speaker (at most every 10 s; force: at a grasp command, at once)."""
        now = self.now()
        if not force and now - self.cmd_t < 4.0:  # 17/11: the voice node has just said it at the command
            return
        if force or now - self.rearm_said_t >= 10.0:
            self.rearm_said_t = now
            self.say_pub.publish(String(data='The gripper is closed. Please wait.'))
            self.get_logger().info('gripper seen closed: "The gripper is closed. Please wait."')

    def on_body(self, msg):
        from franka_thales_experiments.follow.gesture import parse_body, parse_body_extra
        b = parse_body(msg.data)
        now = self.now()
        if b is not None:
            self.body_hist = [x for x in self.body_hist if now - x[0] <= 2.0] + [(now, b)]
        e = parse_body_extra(msg.data)
        if e:
            self.body_extra_hist = [x for x in getattr(self, 'body_extra_hist', []) if now - x[0] <= 2.0] + [(now, e)]

    def on_command(self, msg):
        cmd = msg.data.strip().lower()
        if cmd not in ('follow', 'grasp', 'grasp_off', 'give', 'stop', 'home', 'shake', 'gesture', 'inspect'):
            self.get_logger().warn(f"command '{cmd}' unknown: follow | grasp | grasp_off | give | stop | home | shake | gesture | inspect")
            return
        self.get_logger().info(f"command '{cmd}' (phase {self.phase})")
        self.cmd_t = self.now()
        if cmd not in ('gesture', 'stop'):
            self.gesture_keep = None   # 27/11: another task: the next gesture takes a new reference
        if cmd == 'inspect':
            self.start_inspect()
            return
        if cmd == 'gesture':
            self.start_gesture()
            return
        if cmd == 'stop':  # the arm holds where it is; in a descent or a push it goes back up to where the descent started
            self.frozen = None
            if self.phase in ('DESCEND', 'PUSH', 'GRIP') and self.descend is not None:
                self.frozen = (self.descend['g'] - self.descend['h0'] * self.descend['axis'], self.descend['R'].copy())
            elif self.p_t is not None and self.R_t is not None:
                self.frozen = (self.p_t.copy(), self.R_t.copy())
            self.descend, self.settle_since = None, None
            self.enabled, self.shake_resume = False, None
            self.stop_on_arm, self.stop_gap = False, None
            self.set_phase('STOP', 'command')
            return
        if cmd == 'home':
            self.descend, self.settle_since = None, None
            self.enabled, self.frozen = False, None
            if self.phase != 'HOME':
                self.set_phase('RETURN', 'command home')
            return
        if cmd == 'shake':  # 11/11 (voice "say no"): the same head shake as for an offer out of reach
            # From STOP the head shake happens where the arm stopped, and it stays there.
            if self.phase == 'HOME' and self.home is not None:
                self.shake_step, self.shake_t, self.shake_base, self.shake_resume = 0, self.now(), None, None
                self.set_phase('SHAKE', 'command')
            elif self.phase == 'STOP' and self.frozen is not None:
                self.shake_step, self.shake_t, self.shake_resume = 0, self.now(), None
                self.shake_base = (self.frozen[0].copy(), self.frozen[1].copy())
                self.set_phase('SHAKE', 'command, from the stop pose')
            else:
                # The head shake only from HOME or STOP, never while the arm moves.
                self.get_logger().info(f'shake asked in {self.phase}: only with the robot still (HOME / STOP): ignored')
            return
        if cmd == 'grasp_off':  # the grasp cycle off, the following goes on as it is
            if self.phase in ('DESCEND', 'PUSH', 'GRIP'):
                self.abort_grasp('command: no grasp')
            self.grasp_on = False
            return
        grasp, give = cmd == 'grasp', cmd == 'give'
        self.follow_holding = False   # 24/11: set again below by a 'follow' with the object in the gripper
        if cmd in ('follow', 'grasp', 'give'):
            self.await_cmd = False   # 18/11: the new command after a re-arm
        bel = self.gripper_state(self.now()) if hasattr(self, 'belief') and self.belief(self.now()) is not None else None
        if give and not self.holding and (self.given_empty or self.armed_sure(self.now()) or bel in ('armed', 'empty')):   # 20/11: the cameras' state
            # 17/11: its object already given (fired and empty), or armed (nothing in it): no give of nothing, the arm stays where it is
            self.get_logger().info("'give' with nothing in the gripper (" + ('its object already given' if self.given_empty else 'armed, empty')
                                   + '): not started')
            return
        if self.rearm_wait and self.armed_sure(self.now()):  # 16/11: a new command says go; 17/11: only with the gripper seen armed (sure) fired
            self.rearm_wait = False
        # With the object in the gripper: 'follow' follows the hand holding it, 'grasp' is refused (voice_commands says why),
        # 'give' gives it.
        if self.give_after_grasp and cmd in ('follow', 'grasp', 'give'):
            if cmd != 'give':
                self.base_task = cmd
            if self.holding and self.gripper_open(self.now()) is not True:  # 13/11: an open gripper holds nothing
                if cmd == 'grasp':
                    self.get_logger().warn("'grasp' with the object in the gripper: refused (it cannot take another object)")
                    return
                if cmd == 'follow':
                    self.get_logger().info("'follow' with the object in the gripper: following the hand, holding it (no give)")
                    grasp, give = False, False
                    # Any hand held out is followed (the object is in the gripper); no re-arm wait, no 'object in the hand' start or exit.
                    self.follow_holding, self.rearm_wait = True, False
        if give and cmd == 'give':
            self.give_cmd_t = self.now()  # 16/11: a spoken give: the hand held out is taken as empty (grasp_cycle.give_goal)
        if give:
            self.give_failed_t = -1e9  # 16/11: a give started by hand: no late-firing switch on top of it
        if give:  # 12/11: a give asked ("left hand") checks the gripper again from now, a running check does not time out under it
            self.give_verified, self.give_check_t0 = False, None
        if not self.enabled and self.q is not None and self.p_t is not None:
            # The smooth target starts again from where the arm is (pose_server may have moved it since the stop).
            T = self.fk(self.q)
            if (np.linalg.norm(T[:3, 3] - self.p_t) > 0.01
                    or Rotation.from_matrix(self.R_t.T @ T[:3, :3]).magnitude() > np.radians(3.0)):
                self.get_logger().info('the arm moved while stopped: target reset to the arm')
                self.p_t, self.v_t, self.R_t = T[:3, 3].copy(), np.zeros(3), T[:3, :3].copy()
                self.a_t, self.w_t, self.al_t = np.zeros(3), np.zeros(3), np.zeros(3)
        restart = not self.enabled or give != self.give_on or self.phase == 'STOP'
        if not grasp and self.phase in ('DESCEND', 'PUSH', 'GRIP'):
            self.abort_grasp('command: ' + cmd)
        self.grasp_on, self.give_on = grasp, give
        self.follow_style()
        self.enabled, self.frozen = True, None
        self.stop_on_arm, self.stop_gap = False, None
        if restart and self.phase != 'HOME':  # from a stop, or between take and give: through home, on the same smooth target
            self.descend, self.settle_since = None, None
            self.set_phase('RETURN', 'command ' + cmd)

    def follow_style(self):
        """22/12/2026 (FR3 lab, the user: "the follow has some problem compared with the KUKA"): with follow_alone_kuka a plain 'follow' (no
        grasp asked) is the KUKA's: over the hand, the gripper vertical, no dead band. The grasp's settings (the goal at the standoff of the
        oblique grasp, 7-10 cm behind the object; the 1 / 1.5 cm band: still, then a jump; the camera over the hand) come back with 'grasp'."""
        if not getattr(self, 'follow_alone_kuka', False):
            return
        if not hasattr(self, '_style_grasp'):
            self._style_grasp = {k: getattr(self, k) for k in ('standoff_goal', 'goal_band_xy', 'goal_band_z', 'cam_weight')}
        self.follow_alone = not self.grasp_on and not self.give_on
        for k, v in (dict(standoff_goal=False, goal_band_xy=0.0, goal_band_z=0.0, cam_weight=0.0) if self.follow_alone else self._style_grasp).items():
            setattr(self, k, v)

    def step(self):
        if self.q is None or self.home is None:
            return
        now = self.now()
        dt = 1.0 / self.rate if self.last_step is None else float(np.clip(now - self.last_step, 1e-3, 0.05))
        self.last_step = now  # the real interval: a late tick must not slow the filter down (stutter)
        self.decay(now)
        self.update_presence(now)
        self.update_world(now)
        self.decide_give_after_grasp(now)
        p_goal, R_goal = self.goal(now)
        if not getattr(self, 'follow_alone', False):   # 22/12: a plain follow as on the KUKA, which has no such rule
            p_goal, R_goal = self.up_and_over(p_goal, R_goal, now)   # 11/12
        self._R_goal_dbg = R_goal   # 12/12 diag (grasp_cycle 'turning to its heading')
        bxy, bz = getattr(self, 'goal_band_xy', 0.0), getattr(self, 'goal_band_z', 0.0)
        if (bxy > 0.0 or bz > 0.0) and self.phase in ('CONFIRM', 'FOLLOW'):
            # 12/12/2026 (the user: "oscillations and up-and-down motions of the robot must be kept to the minimum"; twin RN: the TCP 22 cm
            # up and down per approach, 2+ reversals in 80 % of them; the goal (the standoff) moves with the tracked palm and its noise):
            # a soft dead band on the goal while approaching: it moves only by what goes beyond follow_goal_band_xy_m sideways and
            # follow_goal_band_z_m vertically (a hand really moving is still followed, less the band)
            hg = getattr(self, '_goal_held', None)
            if hg is None or getattr(self, '_goal_held_phase_t', None) != self.phase_t and self.phase == 'CONFIRM':
                hg = np.asarray(p_goal, float).copy()
            d = np.asarray(p_goal, float) - hg
            dxy, dz = d[:2], d[2]
            nxy = float(np.linalg.norm(dxy))
            if nxy > bxy:
                hg[:2] += dxy * (1.0 - bxy / nxy)
            if abs(dz) > bz:
                hg[2] += dz - np.sign(dz) * bz
            self._goal_held, self._goal_held_phase_t = hg, self.phase_t
            p_goal = hg.copy()
        else:
            self._goal_held = None
        # With no task running the target IS the arm (FK of the joints), so the views show where it is and the next task starts
        # from there; in STOP only when the arm goes away from the stop pose (moved by pose_server).
        if not self.enabled and self.phase in ('HOME', 'STOP'):
            T = self.fk(self.q)
            take = self.phase == 'HOME'
            if self.phase == 'STOP' and self.frozen is not None and not getattr(self, 'stop_on_arm', False):
                d = float(np.linalg.norm(T[:3, 3] - self.frozen[0]))
                prev = getattr(self, 'stop_gap', None)
                # "Another controller moved the arm" = 5 cm away and still going away over a full second, above min_tcp_z, at most
                # stop_follow_max_m from the stop pose (a lagging arm after a stop must not drag the target down).
                self.stop_gap = (now, d) if prev is None or now - prev[0] >= 1.0 else prev
                if (d > 0.05 and prev is not None and now - prev[0] >= 1.0 and d > prev[1] + 0.01
                        and T[2, 3] >= self.min_tcp_z and d <= self.stop_follow_max):
                    self.stop_on_arm = True   # moved by another controller: from now on the arm is the stop pose
                    self.get_logger().info('the arm is moved by another controller while stopped: the target follows the arm')
            if self.phase == 'STOP' and getattr(self, 'stop_on_arm', False):
                if T[2, 3] < self.min_tcp_z:   # 20/11: never down to the cabinet following the arm: the stop pose holds
                    self.stop_on_arm = False
                    self.get_logger().warn(f'stopped arm at z {100 * T[2, 3]:.0f} cm, under min_tcp_z: the target stays at the stop pose', throttle_duration_sec=2.0)
                else:
                    self.frozen, take = (T[:3, 3].copy(), T[:3, :3].copy()), True
            if take:
                p_goal, R_goal = T[:3, 3].copy(), T[:3, :3].copy()
                self.p_t, self.R_t = T[:3, 3].copy(), T[:3, :3].copy()
                self.v_t, self.a_t, self.w_t, self.al_t = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
        # A floor for every target: min_tcp_z outside the grasp phases, and target_floor_m (cabinet top + gripper) always.
        p_goal = p_goal.copy()
        p_goal[2] = max(p_goal[2], self.target_floor if self.phase in ('DESCEND', 'PUSH', 'GRIP', 'LIFT') else max(self.target_floor, self.min_tcp_z))
        if self.phase in ('CONFIRM', 'FOLLOW', 'DESCEND', 'PUSH', 'GRIP'):
            p_goal = p_goal.copy()
            # the hand coming up towards the gripper: from the raw palm, no filter in between
            if self.phase == 'FOLLOW' and self.palm_raw is not None and now - self.tracked_t <= 0.2:
                p_goal[2] = max(p_goal[2], float(getattr(self, 'palm_raw_z', self.palm_raw[2])) + self.keep_out)   # 24/11: spike-gated
                # upwards, the height follows the raw palm once it is clearly over the filtered one: the filter stays for everything else, so nothing changes at rest
                self.raw_z = (self.raw_z + [float(getattr(self, 'palm_raw_z', self.palm_raw[2]))])[-3:]   # 24/11: spike-gated
                zs = [x for x in self.z_hist if x[0] >= self.tracked_t - self.z_fit_s]
                if self.z_fit_s > 0.0 and len(zs) >= 4 and zs[-1][0] - zs[0][0] >= 0.15:
                    tz = np.array([x[0] for x in zs]) - self.tracked_t
                    v_up, z_now = np.polyfit(tz, np.array([x[1] for x in zs]), 1)  # height at the last frame and its speed, from all of the last z_fit_s
                    v_up, z_now = float(v_up), float(z_now)
                else:
                    z_now = float(np.median(self.raw_z))
                    v_up = float(self.palm_v[2]) if self.palm_v is not None else 0.0
                floor = -1e9
                if self.z_up_margin > 0.0:
                    floor = z_now + self.view_m + self.z_off - self.z_up_margin
                # a rising hand: where it will be in predict_up_s (only upwards: away from the hand, never towards it)
                if self.predict_up_s > 0.0 and v_up > 0.03:
                    # rising: no margin (the margin keeps the jitter of a still hand out, there is none in a rise)
                    floor = max(floor, z_now + self.view_m + self.z_off + min(v_up, self.predict_up_v) * self.predict_up_s)
                # The object's height over the palm (obj_h): one number per hold, the obj_top_q quantile of the last obj_top_win_s of
                # D405 points (0..obj_rel_max_m), moved only beyond obj_band_m, up at obj_up_m_s, down slowly at obj_down_m_s.
                # Floor = palm height + obj_h + clearance; reset at home.
                hist = getattr(self, 'obj_top_hist', [])
                if self.obj_clear > 0.0 and self.obj_seen is not None and now - self.obj_seen[0] <= 0.2 and now - self.hold_h_t <= 0.5 \
                        and float(np.linalg.norm(self.obj_seen[1][:2] - self.palm_raw[:2])) <= 0.2:
                    rel = float(self.obj_seen[1][2]) - z_now
                    if (not hist or hist[-1][0] != self.obj_seen[0]) and -0.02 <= rel <= self.obj_rel_max:
                        hist.append((self.obj_seen[0], rel))
                hist = self.obj_top_hist = [x for x in hist if now - x[0] <= self.obj_top_win]
                if self.obj_clear > 0.0 and len(hist) >= 5:
                    est = float(np.percentile([r for _, r in hist], self.obj_top_q))
                    if self.obj_h is None:
                        self.obj_h = est
                    elif est > self.obj_h + self.obj_band:
                        self.obj_h += min(est - self.obj_h - self.obj_band, self.obj_up * dt)
                    elif est < self.obj_h - self.obj_band:
                        self.obj_h -= min(self.obj_h - self.obj_band - est, self.obj_down * dt)
                if self.obj_clear > 0.0 and self.obj_h is not None:
                    floor = max(floor, z_now + self.obj_h + self.obj_clear)
                if self.floor_down > 0.0 and self.z_floor is not None and v_up > self.floor_release_v:
                    floor = max(floor, self.z_floor - (self.floor_down if v_up > self.floor_rise_v else self.floor_down_still) * dt)
                self.z_floor = floor
                p_goal[2] = max(p_goal[2], floor)
            elif self.phase == 'FOLLOW' and self.z_floor is not None and self.floor_down > 0.0:
                self.z_floor -= self.floor_down * dt  # palm not tracked for a moment: the floor goes down slowly, no step
                p_goal[2] = max(p_goal[2], self.z_floor)
            if self.phase != 'FOLLOW':
                self.z_floor = None
            if self.phase in ('HOME', 'RETURN', 'STOP'):
                self.obj_h, self.obj_top_hist = None, []  # 16/11: one object height per hold
                self.obj_off, self.obj_off_t = np.zeros(2), None  # 16/11: one object offset per hold
            p_goal[2] = np.clip(p_goal[2], grasp_floor(self), self.max_tcp_z)  # whatever the palm estimate says
            # not over the base: there the shortest way for the joints can be the arm turning round (simulation, 6/11)
            r = float(np.linalg.norm(p_goal[:2]))
            if r < self.min_radius:
                p_goal[:2] *= self.min_radius / max(r, 1e-6)
            # reach_clamp off by default: the follower already goes as near as its joint limits allow.
            if self.reach_clamp:
                p_goal = self.clamp_reach(p_goal, R_goal)
        # Critically damped third-order filter on the position (continuous acceleration), speed capped.
        w = np.full(3, self.omega)
        # For approach_s after the start the filter is slower (approach_omega), then back to target_omega over
        # approach_blend_s: one bell of speed to the hand, then the quick following.
        if self.phase in ('CONFIRM', 'FOLLOW') and self.approach_omega > 0.0:
            k = float(np.clip((now - self.approach_t - self.approach_s) / self.approach_blend, 0.0, 1.0))
            w[:] = self.approach_omega + k * (self.omega - self.approach_omega)
        if p_goal[2] > self.p_t[2]:  # upwards faster: away from the hand, and the hand may be coming up
            w[2] = self.omega_up
        # The goal's own velocity fed forward (smoothed, capped) while following: no lag on a steady motion.
        v_goal = np.zeros(3)
        k_app = float(np.clip((now - self.approach_t - self.approach_s) / self.approach_blend, 0.0, 1.0)) if self.approach_omega > 0.0 else 1.0
        # 12/11: no hand velocity in the goal with a joint within 8 deg of its limit (the follower's Ruckig runs past a goal that moves)
        near_limit = self.q is not None and bool(np.any((self.q < self.lo + 0.14) | (self.q > self.hi - 0.14)))
        if self.goal_ff > 0.0 and self.phase == 'FOLLOW' and self.prev_goal is not None and not near_limit:
            raw = (p_goal - self.prev_goal) / dt
            self.v_goal_f = self.v_goal_f + min(1.0, dt / self.goal_ff_tau) * (raw - self.v_goal_f)
            sv = float(np.linalg.norm(self.v_goal_f))
            v_goal = k_app * self.goal_ff * self.v_goal_f * min(1.0, self.goal_ff_vmax / max(sv, 1e-9))  # none in the approach: one motion
            v_goal[2] = 0.0  # horizontal only: the height has its own rules (floor over a rising hand, z offset)
        else:
            self.v_goal_f = np.zeros(3)
        self.prev_goal = p_goal.copy()
        # No filter (target_direct) only in the free FOLLOW; the approach and a grasp in view keep the smooth filter.
        direct = self.target_direct and self.phase == 'FOLLOW' and not (self.grasp_on and self.grasp_fresh(now))
        if self.target_direct and not direct and getattr(self, '_was_direct', False):
            self.a_t = np.zeros(3)  # into the filter from the direct target: its acceleration was a difference of steps
        self._was_direct = direct
        if direct and (self.target_pd or self.target_mj):
            vff = np.asarray(self.follow_point_v if (self.ff_from_point and self.follow_simple) else self.follow_velocity(), float).copy()
            if self.ff_from_goal:
                # Feed-forward = the final goal's own velocity (low-passed ff_point_tau_s): 0 while it holds, in all three axes.
                if self._goal_prev is not None and now > self._goal_prev[0]:
                    h = now - self._goal_prev[0]
                    a = min(1.0, h / self.ff_point_tau) if self.ff_point_tau > 0.0 else 1.0
                    self.goal_v = self.goal_v + a * ((p_goal - self._goal_prev[1]) / h - self.goal_v)
                self._goal_prev = (now, p_goal.copy())
                vff = self.goal_v.copy()
            low, high = self.predict_gate
            sp_ff = float(np.linalg.norm(vff))
            vff *= float(np.clip((sp_ff - low) / (high - low), 0.0, 1.0)) if high > low else 1.0  # no feed-forward of a still hand's noise
            if self.follow_simple and self.follow_band > 0.0:
                held = not self.band_moving
            else:
                held = (getattr(self, '_still2', None) or {}).get('is_still', False) if self.follow_simple else self.is_still
            if held:
                vff[:] = 0.0  # the dead band holds the goal: no velocity to feed
            if self.target_mj:  # 14/11: minimum-jerk law (follow/params.py), integrated from the jerk
                T = self.mj_T
                jm = 60.0 * (p_goal - self.p_t) / T ** 3 + 36.0 * (vff - self.v_t) / T ** 2 - 9.0 * self.a_t / T
                if self.pd_jmax > 0.0:
                    nj = float(np.linalg.norm(jm))
                    if nj > self.pd_jmax:
                        jm *= self.pd_jmax / nj
                acc = self.a_t + jm * dt
            else:
                wpd = self.pd_w
                if self.approach_pd and self.approach_omega > 0.0:  # 17/11 (params.approach_pd)
                    wpd = self.approach_omega + k_app * (self.pd_w - self.approach_omega)
                    vff = vff * k_app
                acc = wpd ** 2 * (p_goal - self.p_t) + 2.0 * wpd * (vff - self.v_t)
            na = float(np.linalg.norm(acc))
            if na > self.pd_amax:
                acc *= self.pd_amax / na
            # Optional jerk cap (pd_jmax, 0 = off): the palm noise reaches the target as acceleration steps.
            if self.pd_jmax > 0.0 and not self.target_mj:
                da = acc - self.a_t
                nd = float(np.linalg.norm(da))
                if nd > self.pd_jmax * dt:
                    acc = self.a_t + da * (self.pd_jmax * dt / nd)
            self.a_t = acc
            self.v_t = self.v_t + acc * dt
            j = None
        elif direct:
            # no filter: the target goes to the goal at once, at most at the speed cap (a jump of the goal is crossed at that speed)
            step = p_goal - self.p_t
            n = float(np.linalg.norm(step))
            cap = self.v_max * dt
            v_new = (step if n <= cap else step * (cap / n)) / dt
            self.a_t = (v_new - self.v_t) / dt
            self.v_t = v_new
            j = None
        else:
            j = w ** 3 * (p_goal - self.p_t) + 3.0 * w * w * (v_goal - self.v_t) - 3.0 * w * self.a_t
        # Jerk and acceleration of the target capped: small moves stay in the linear part, starts and stops are softened.
        if j is None:
            pass
        elif self.max_jerk > 0.0:
            nj = float(np.linalg.norm(j))
            if nj > self.max_jerk:
                j *= self.max_jerk / nj
        if j is not None:
            self.a_t = self.a_t + j * dt
        if j is not None and self.max_acc > 0.0:
            na = float(np.linalg.norm(self.a_t))
            if na > self.max_acc:
                self.a_t *= self.max_acc / na
        if j is not None:
            self.v_t = self.v_t + self.a_t * dt
        s = float(np.linalg.norm(self.v_t))
        v_cap = self.v_max
        if self.phase in ('DESCEND', 'PUSH', 'GRIP'):
            v_cap = 2.0 * self.descend_v
        elif self.approach_vmax > 0.0 and self.phase in ('CONFIRM', 'FOLLOW'):  # 17/11 (params.approach_v_max_m_s)
            k_v = float(np.clip((now - self.approach_t - self.approach_s) / max(self.approach_blend, 1e-3), 0.0, 1.0))
            v_cap = min(v_cap, self.approach_vmax + k_v * (self.v_max - self.approach_vmax))
        if s > v_cap:
            self.v_t *= v_cap / s
            u = self.v_t / v_cap   # 19/11 review: the unit direction of the CAPPED velocity (it was divided by the old speed s twice)
            self.a_t -= max(0.0, float(self.a_t @ u)) * u  # no push past the cap
        if self.phase == 'FOLLOW':
            self.cap_velocity(now, dt)
        else:
            self.v_cap = self.v_lat = None
        self.p_t = self.p_t + self.v_t * dt
        # Orientation: the same third-order filter on the rotation error, angular speed capped at rot_rate.
        e = so3_log(R_goal @ self.R_t.T)
        shaking = self.phase == 'SHAKE'
        # 6/11 lab: with omega up to 12 the wrist followed at 7 rad/s and the tool rocked as it arrived (tilt rate 35 deg/s, p95): its own, slower
        wr = (1.6 * w) if shaking else self.rot_omega
        jr = wr ** 3 * e - 3.0 * wr * wr * self.w_t - 3.0 * wr * self.al_t
        self.al_t = self.al_t + jr * dt
        self.w_t = self.w_t + self.al_t * dt
        sw = float(np.linalg.norm(self.w_t))
        cap = self.shake_rate if shaking else self.rot_rate
        if sw > cap:
            self.w_t *= cap / sw
        self.R_t = Rotation.from_rotvec(self.w_t * dt).as_matrix() @ self.R_t
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, self.p_t)
        q = Rotation.from_matrix(self.R_t).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, q)
        tw = TwistStamped()
        tw.header = msg.header
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = map(float, self.v_t)
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = map(float, self.w_t)
        self.twist_pub.publish(tw)
        self.pub.publish(msg)
        if self.palm is not None:
            self.debug_pub.publish(Float64MultiArray(data=[*map(float, self.palm), *map(float, self.view_off), float(self.z_off), float(self.far),
                                                           *map(float, p_goal), float(self.is_still), *getattr(self, 'debug_f', (1.0, 1.0)), float(self.hold_score),
                                                           float(self.latched)]))
        self.get_logger().info(f'{self.phase}: evidence {self.evidence:.2f}, hand {"yes" if self.present else "no"}, '
                               f'target {100 * np.linalg.norm(p_goal - self.p_t):.1f} cm from its goal, '
                               f'goals out of reach {self.unreachable_n}', throttle_duration_sec=1.0)


def main(args=None):
    run_node(HandoverManager, args=args)


if __name__ == '__main__':
    main()
