"""Voice commands: /voice/transcription -> a command for handover_manager (/handover/command) + a spoken answer (/voice/say).

"franka, follow" follow (the arm follows the hand with an object)   "franka, grasp" / "take it" grasp (follow + grasp cycle)
"stop grasping" grasp_off   "give it to me" give   "stop" stop   "continue" the mode before the stop   "go home" home
"what are you doing?" its state   "left / right / any hand" the hand to watch (also inside a command)   "gesture" gesture mode
Gestures (gesture_commands): a fist held gesture_hold_s = stop, an open palm while stopped = continue.
A command counts only after the wake words ("franka", "hey robot" and how the recogniser mishears them); a short
utterance with "stop" is obeyed without them. Say "take it", not "start grasping": Moonshine hears "start" as "stop".
Parsing in utils/voice_parsing.py, without ROS (test/test_voice_commands.py)."""

from franka_thales_experiments.utils.params import yaml_params
from franka_thales_experiments.utils.voice_parsing import (EVENTS, GUIDE, GUIDE_FIXED, PHASE_SAY, QUIET, SAY, gesture_command, parse,
                                                          pose_of, side_of, split_commands)

def make_node():
    """The VoiceCommands node (class built here: ROS imports only when it starts)."""
    from rclpy.node import Node
    from std_msgs.msg import String

    class VoiceCommands(Node):
        def __init__(self):
            super().__init__('voice_commands')
            par = yaml_params(self, 'voice_commands')
            self.window = float(par('wake_window_s'))
            self.stop_free = bool(par('stop_without_wake'))
            self.require_wake = bool(par('require_wake'))
            self.bare_commands = bool(par('bare_commands'))  # 17/11: false = the name needed for every command but stop
            self.events = bool(par('announce_events'))
            self.chatty = bool(par('chatty'))
            self.last_pose = None
            self.awake_t, self.phase, self.mode, self.holding = -1e9, 'HOME', 'follow', False
            self.mode = str(par('start_mode'))
            # follow / grasp start from the 'home' pose (10 cm higher than 'handover': the D405 frames the hand from farther).
            self.follow_pose = str(par('follow_pose'))  # 12/11: the task a thumb up starts first (lab_grasp.sh: grasp)
            self.cmd_pub = self.create_publisher(String, '/handover/command', 10)
            # pose_server: "go home / work / candle" through the pose action (joint trajectory controller). Off in the hand-over
            # runs, where the arm belongs to handover_manager.
            self.use_poses = bool(par('pose_server'))
            self.pose_goal = None
            self.task_on = False  # follow / grasp / give running (for the gestures)
            # The running task ('follow' until a stop; 'grasp' / 'give' until released or stopped) or pose move: while it runs
            # only stop (follow also accepts grasp); see busy().
            self.busy_task = None
            self.just_grasped = False
            self.arm, self.shake_queue, self.q, self.js_sub = 'poses', [], None, None  # 11/11: also without pose_server (the node died on "go work")
            if self.use_poses:
                from rclpy.action import ActionClient
                from franka_thales_msgs.action import MoveToPose
                self.MoveToPose = MoveToPose
                self.pose_client = ActionClient(self, MoveToPose, '/pose_server/move_to_pose')
                # One arm, two controllers: poses (and "say no" when not following) through pose_server and the trajectory
                # controller, follow / grasp / give through handover_manager and the velocity controller; switching stops the other.
                from controller_manager_msgs.srv import SwitchController
                from sensor_msgs.msg import JointState
                self.SwitchController = SwitchController
                self.switch_client = self.create_client(SwitchController, '/controller_manager/switch_controller')
                self.arm = 'poses'  # the lab start: the trajectory controller is the active one (checked below)
                from controller_manager_msgs.srv import ListControllers
                lister = self.create_client(ListControllers, '/controller_manager/list_controllers')

                def listed(future):
                    active = {c.name for c in (future.result().controller if future.result() else []) if c.state == 'active'}
                    self.arm = 'follow' if 'joint_velocity_controller' in active else 'poses'
                    self.get_logger().info(f'active controller at start: {self.arm}')
                if lister.wait_for_service(timeout_sec=2.0):
                    lister.call_async(ListControllers.Request()).add_done_callback(listed)
                self.lister, self.ListControllers = lister, ListControllers
                # With a follow / grasp / give / gesture task and no pose move, check every second that the velocity controller is
                # the active one.
                self.create_timer(1.0, self.check_controller)
                self.q, self.shake_queue, self.js_sub, self.JointState = None, [], None, JointState
                # /joint_states (250 Hz) subscribed only while a "say no" needs it (15 % of a core otherwise). Shake of shake_deg.
                self.shake_deg = float(par('shake_deg'))
                self.shake_s = float(par('shake_s'))  # centre -> side of the wrist turn, for "say no" with pose_server
            self.hand_pub = self.create_publisher(String, '/handover/hand_request', 10)
            # The tracker's hand held out while the other is requested: "that is your left hand", at most every 8 s.
            self.gesture_unplug_s = float(par('gesture_unplug_s'))   # 25/11: the notice to unplug the D405 cable before gesture (0: none)
            # The D405 counts as connected while its camera_info keeps coming; unplugged: the gesture mode starts at once.
            from sensor_msgs.msg import CameraInfo
            self.d405_t, self.up_t = -1e9, self.now()
            self.create_subscription(CameraInfo, str(par('d405_info_topic')),
                                     lambda m: setattr(self, 'd405_t', self.now()), 1)
            self.req_side, self.wrong_said_t = None, -1e9
            self.create_subscription(String, '/handover/wrong_hand', self.on_wrong_hand, 10)
            # Obstacle check at start: 3 s of obstacle_distance on the moving part with the arm still; a control point under
            # 12 cm in >= 30 % of the messages, or no distances within 40 s: gesture refused for the whole run.
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from franka_thales_msgs.msg import MultiLinkDistance
            self.cbf_links = tuple(str(par('gesture_safety_links')).split(','))
            self.cbf_margin = float(par('gesture_obstacle_margin_m'))
            self.cbf_rows, self.cbf_t0, self.cbf_start = [], None, self.now()
            self.gesture_blocked = None if bool(par('cbf_check')) else ''   # None: not decided yet; then '' (ok) or the reason
            self.create_subscription(MultiLinkDistance, '/cbf/per_link_distances', self.on_cbf_check,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_timer(1.0, self.cbf_check_timeout)
            self.label_pub = self.create_publisher(String, '/handover/grasp_label', 10)   # 22/11: the user's outcome of the last grasp
            self.gestures = bool(par('gesture_commands'))
            # The gestures' on / off state, latched (a tracker starting later gets it too).
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from std_msgs.msg import Bool
            self.Bool = Bool
            self.gesture_mode_pub = self.create_publisher(Bool, '/handover/gesture_mode', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.gesture_mode_pub.publish(Bool(data=self.gestures))
            self.gesture_hand = str(par('gesture_hand'))  # standby | active
            from franka_thales_experiments.utils.hand_gesture import GestureFilter
            self.gesture_filter = GestureFilter(float(par('gesture_hold_s')))
            # 24/11 evening: the GESTURE mode (follow/gesture.py): a closed hand held this long ends it
            self.teleop, self.teleop_filter = False, GestureFilter(float(par('gesture_stop_hold_s')))
            # gesture_controller_off: the fist ends the KUKA external control (robot_manager deactivate), the thumb up opens it
            # again (3-5 s). At start the session is closed.
            self.gesture_off = bool(par('gesture_controller_off'))
            self.session = None  # True active, False closed, None unknown / busy
            if self.gesture_off:
                from lifecycle_msgs.msg import Transition
                from lifecycle_msgs.srv import ChangeState, GetState
                self.Transition, self.ChangeState = Transition, ChangeState
                self.lc_change = self.create_client(ChangeState, '/robot_manager/change_state')
                self.lc_get = self.create_client(GetState, '/robot_manager/get_state')
                self.GetState = GetState
                self.session_timer = self.create_timer(1.0, self.close_at_start)
            self.create_subscription(String, '/handover/gesture', self.on_gesture, 10)
            self.say_pub = self.create_publisher(String, '/voice/say', 10)
            self.create_subscription(String, '/voice/transcription', self.on_text, 10)
            self.create_subscription(String, '/handover/grasp_phase', self.on_phase, 10)
            self.create_subscription(String, '/handover/grasp_result', self.on_result, 10)
            # The armed fingers the grasp node sees on the D405 (/handover/gripper_open_seen), last second.
            from std_msgs.msg import Bool as _Bool
            self.fingers = []
            # 17/11: the gripper state of handover_manager (armed | holding | empty | closed), 10 Hz; the fingers above when it is not there
            self.gstate, self.gstate_t = None, -1e9
            # handover_manager's world state (docs/STATE_MACHINE.md): what the robot holds, the refusals, the commands waiting for
            # an unknown state, the spoken events.
            self.world, self.world_t, self.pending, self.unknown_said_t = None, -1e9, None, -1e9
            self.create_subscription(String, '/handover/world_state', self.on_world, 10)
            # 1/12: the gripper's changes said only once stable and with the hand away from the pads (GripperAnnouncer)
            from franka_thales_msgs.msg import HandoverDistance
            from franka_thales_experiments.utils.voice_parsing import GripperAnnouncer
            self.announcer = GripperAnnouncer()
            self.create_subscription(HandoverDistance, '/handover/distance',
                                     lambda m: self.announcer.hand(self.now(), float(m.distance) if m.valid else None), 10)
            self.create_timer(0.25, self.announce_gripper)
            self.create_subscription(String, '/handover/gripper_state', lambda m: (setattr(self, 'gstate', m.data), setattr(self, 'gstate_t', self.now())), 10)
            self.hand_request_s = float(self.declare_parameter('hand_request_s', 15.0).value)   # 20/11: a named hand lasts this long without a give
            self.create_subscription(_Bool, '/handover/gripper_open_seen',
                                     lambda m: self.fingers.append((self.now(), bool(m.data))) or self.fingers.__setitem__(
                                         slice(None), [f for f in self.fingers if self.now() - f[0] <= 1.0]), 10)
            self.get_logger().info('voice commands ready: "hey robot, follow me | take it | stop grasping | give it to me | stop | '
                                   'continue | go home | what are you doing"')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def d405_connected(self):
            """26/11: the D405 is sending (a camera_info in the last 2 s)."""
            return self.now() - getattr(self, 'd405_t', -1e9) <= 2.0

        def d405_missing(self):
            """26/11: no D405 for 3 s, the node up for 10 s at least (its camera_info may come a few seconds after the start)."""
            if not hasattr(self, 'up_t'):
                self.up_t = self.now()
            return self.now() - self.up_t > 10.0 and self.now() - getattr(self, 'd405_t', -1e9) > 3.0

        def close_at_start(self):
            """Once, when robot_manager answers: an active session is closed (the arm waits for the first thumb up)."""
            if not self.lc_get.service_is_ready():
                return
            self.session_timer.cancel()

            def got(future):
                r = future.result()
                active = r is not None and r.current_state.id == 3  # PRIMARY_STATE_ACTIVE
                if active:
                    self.set_session(False, 'start: external control closed, waiting for a THUMB UP')
                else:
                    self.session = False
                    self.get_logger().info('start: external control not active, waiting for a THUMB UP')
            self.lc_get.call_async(self.GetState.Request()).add_done_callback(got)

        def set_session(self, on, why, then=None):
            """robot_manager activate (on) / deactivate; then() after a successful activate."""
            if not self.lc_change.service_is_ready():
                self.get_logger().warn('robot_manager not reachable: external control unchanged')
                return
            req = self.ChangeState.Request()
            req.transition.id = self.Transition.TRANSITION_ACTIVATE if on else self.Transition.TRANSITION_DEACTIVATE
            self.session = None

            def done(future):
                ok = future.result() is not None and future.result().success
                self.session = on if ok else (not on if on else None)
                self.get_logger().info(f'{why}: external control {"ON" if on else "OFF"} {"ok" if ok else "FAILED"}')
                if on and not ok:
                    self.say('I cannot start: check the pendant.')
                if ok and then is not None:
                    then()
            self.lc_change.call_async(req).add_done_callback(done)

        def guide_text(self, busy):
            """25/11: (what the robot is doing, what the operator can say now) for a refused command."""
            if busy == 'pose':
                return None, GUIDE_FIXED[0]
            if busy == 'gesture':
                return None, GUIDE_FIXED[1]
            now_ = PHASE_SAY.get(self.phase)
            if busy == 'follow':
                return now_, GUIDE['follow']
            if busy == 'grasp' and self.has_object():
                return now_, GUIDE['grasp_object']
            return now_, GUIDE['other']

        def say_guide(self, state, what):
            self.get_logger().info(f'guide: {state or ""} {what}')
            if state:
                self.say(state)
            self.say(what)

        def mode_text(self):
            """The mode in a short sentence: stopped, a pose, or follow / grasp / give."""
            if self.phase == 'STOP':
                return 'I am stopped.'
            if self.use_poses and self.arm != 'follow':
                return f'Pose mode, {self.last_pose}.' if self.last_pose else 'Pose mode.'
            return {'follow': 'Follow mode.', 'grasp': 'Grasp mode.', 'give': 'Give mode.'}.get(self.mode, 'Follow mode.')

        def on_result(self, msg):
            r, _, how = msg.data.partition('|')
            self.result_t, self.result_kind = self.now(), r
            if r == 'held':
                self.say('Got it.')
            elif r == 'lost':   # 24/11: fired and empty: the object is not in it, the gripper must be re-armed
                self.say('I lost it. Rearm the gripper.')
            elif r == 'missed':
                if how == 'fired':   # (literal calls: voice_speech prepares the sentences it finds as self.say('...'))
                    self.say('I missed it. Rearm the gripper.')
                else:   # 20/11: the gripper still armed: the follow node tries again by itself
                    self.say("I missed it. I'll try again.")

        def say(self, text):
            if not self.chatty and (text in QUIET or text.endswith(' reached.')):
                return
            self.say_pub.publish(String(data=text))

        def on_phase(self, msg):
            phase = msg.data.split('|')[0]
            reason = msg.data.split('|', 1)[1] if '|' in msg.data else ''
            # "Released" is said only when the D455 sees the object in the hand (the torques do not see a pull at rest).
            silent = ((phase == 'RELEASED' and not reason.startswith('taken')) or (phase == 'OFFER' and reason.startswith('the hand moved'))
                      or (phase == 'SHAKE' and reason.startswith('command')))   # 20/11: after "No." no "Please come closer." (171304 at 254 s)
            # 24/11 evening: the GESTURE mode ended by the follow itself (the hand too fast -> STOP): off here too, said why
            if getattr(self, 'teleop', False) and self.phase == 'GESTURE' and phase != 'GESTURE':
                self.end_teleop()
                self.busy_task = None
                if reason.startswith('gesture: the hand too fast'):
                    self.say('Your hand moved too fast. Gesture mode off.')
                    self.phase = phase
                    return
            # 1/12 (the user: with an object in the gripper and another in the hand, it must ask to put that one down first)
            if phase == 'HOME' and reason.startswith('hand busy'):
                self.say('You have something in your hand. Put it down first, then I will give you mine.')
                return
            if phase == 'GESTURE' and phase != self.phase:
                self.say('Gesture mode. Move your open hand, close it to stop.')
            if phase != self.phase and self.events and phase in EVENTS and not silent:
                self.say(EVENTS[phase])
            # 20/11 (the user: "when it goes back home and loses the follow, say why, briefly")
            if phase == 'RETURN' and phase != self.phase and self.events and self.now() - getattr(self, 'why_said_t', {}).get(reason[:12], -1e9) > 10.0:
                self.why_said_t = {**getattr(self, 'why_said_t', {}), reason[:12]: self.now()}   # 20/11: the same reason at most every 10 s
                if reason.startswith('hand gone, the object'):
                    # A failed give is said 2 s later from the world state: still in the gripper, or taken.
                    self.give_fail_t = self.now()
                    def after_give():
                        self.give_fail_timer.cancel()
                        g = self.world_gripper()
                        if g == 'closed_object':
                            self.say('You took your hand away. I still have the object.')
                        elif g in ('closed_empty', 'armed'):
                            self.say('Released.')
                    self.give_fail_timer = self.create_timer(2.0, after_give)
                elif reason.startswith('hand gone'):
                    self.say('I lost your hand.')
                elif reason.startswith('hand out of reach'):
                    self.say('Your hand is out of my reach.')
                elif reason.startswith('object gone'):
                    # "Object gone" is said 2 s later, and only if a follow / grasp task is still on and the arm has not started again
                    # on an object, taken it, or been stopped.
                    hand = reason.startswith('object gone, the hand')
                    for tm in ('gone_timer', 'lost_timer'):
                        if getattr(self, tm, None) is not None:
                            getattr(self, tm).cancel()
                    def gone_say():
                        self.gone_timer.cancel()
                        if (self.busy_task in ('follow', 'grasp') and self.phase not in ('CONFIRM', 'FOLLOW', 'STOP')
                                and not (self.gstate == 'holding' and self.now() - self.gstate_t <= 1.0)):
                            self.say("I can't see the object in your hand any more." if hand else "I can't see the object any more.")
                    self.gone_timer = self.create_timer(2.0, gone_say)
                elif reason.startswith('hand not held out'):
                    # "Hand taken back" is said 1.5 s later, and not if the arm has meanwhile started again on the hand.
                    if getattr(self, 'out_timer', None) is not None:
                        self.out_timer.cancel()
                    def out_say():
                        self.out_timer.cancel()
                        if self.phase not in ('CONFIRM', 'FOLLOW', 'OFFER', 'PRESENT'):
                            self.say('Your hand is not held out any more.')
                    self.out_timer = self.create_timer(1.5, out_say)
                elif reason.startswith('false alarm'):
                    self.say('Your hand looks empty to me.')
            if phase == 'LIFT':  # the robot has the object: "left hand" / "right hand" now means "give it to that hand"
                self.holding, self.just_grasped = True, True
            elif phase == 'RELEASED':
                self.holding = False
                if self.busy_task in ('grasp', 'give'):
                    self.get_logger().info(f'{self.busy_task} done (released): every command available again')
                    self.busy_task = None
                # After a give to a named hand the hand request goes back to auto.
                if getattr(self, 'give_side', None) and getattr(self, 'hand_pub', None) is not None:
                    self.hand_pub.publish(String(data='auto'))
                    self.get_logger().info(f'given to the {self.give_side} hand: hand request back to auto')
                self.give_side = None
                self.req_side = None
            # 11/11: grasp -> give -> grasp is now handover_manager's give_after_grasp (lab_voice.sh turns it on), also without voice
            if phase == 'OFFER':
                self.mode = 'give'
            elif phase == 'RELEASED':
                self.mode = 'grasp'
            if (self.busy_task is None and self.task_on and phase in ('CONFIRM', 'FOLLOW', 'DESCEND', 'PUSH', 'GRIP', 'LIFT', 'OFFER', 'PRESENT')
                    and self.mode in ('follow', 'grasp', 'give')):
                self.busy_task = self.mode   # 18/11: a task started late (after the re-arm) is running from here
            if phase == 'STOP' and self.phase != 'STOP' and self.busy_task is not None:
                self.get_logger().info(f'{self.busy_task} over (the arm stopped): every command available again')
                self.busy_task = None
            self.phase = phase

        def end_teleop(self):
            """24/11 evening: the GESTURE mode off; the tracker's hand model back to what the thumb gestures need."""
            self.teleop = False
            self.gesture_mode_pub.publish(self.Bool(data=self.gestures))

        def on_gesture(self, msg):
            labels = dict(f.split('=') for f in msg.data.split() if '=' in f)
            # 24/11 evening: in the GESTURE mode a closed hand (a fist held ~0.4 s, either hand) ends it, as "kuka, stop"
            if getattr(self, 'teleop', False):
                fist = 'fist' if 'fist' in labels.values() else None
                if self.teleop_filter.update(fist, self.now()) == 'fist':
                    self.get_logger().info('gesture mode: closed hand: stop')
                    self.end_teleop()
                    self.handle_text(String(data='stop'))
                    self.say('Gesture mode off.')
                return
            if not self.gestures:
                return
            # 11/11: either hand, as long as it is raised with the fingers up (the tracker sends a label only then)
            label = next((labels.get(k) for k in (self.gesture_hand, 'active', 'standby') if labels.get(k, 'none') != 'none'), 'none')
            event = self.gesture_filter.update(None if label == 'none' else label, self.now())
            cmd = gesture_command(event, self.task_on)
            if cmd is None:
                return
            self.get_logger().info(f'gesture {event}: {cmd}')
            if cmd == 'start':
                # 12/11: with the object in the gripper (stopped before the give) the thumb up goes on with the give, not a new grasp
                task = 'give' if self.has_object() else (self.mode if self.mode in ('follow', 'grasp') else 'grasp')
                if self.gesture_off and self.session is not True:
                    if self.session is None:
                        self.get_logger().info('thumb up: external control busy, ignored')
                        return
                    self.set_session(True, 'thumb up', lambda task=task: self.handle_text(String(data=task)))
                else:
                    self.handle_text(String(data=task))
            else:
                self.handle_text(String(data='stop'))
                if self.gesture_off and self.session is not False:
                    self.set_session(False, 'fist')

        def on_text(self, msg):
            # 11/11: an error in one utterance must never kill the node: without it no "stop" is heard any more
            try:
                segs = split_commands(msg.data, self.stop_free, self.require_wake, self.bare_commands)
                if len(segs) > 1:
                    self.get_logger().info(f'{len(segs)} commands in one utterance: {segs}')
                for seg in segs:
                    self.handle_text(String(data=seg) if len(segs) > 1 else msg)
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f'voice command error: {error!r}')
                if parse(msg.data)[0] == 'stop':
                    self.cmd_pub.publish(String(data='stop'))

        def handle_text(self, msg):
            intent, rest = parse(msg.data, self.now() - self.awake_t <= self.window, self.stop_free, self.require_wake, self.bare_commands)
            if intent is None:
                return
            self.awake_t = -1e9
            if intent == 'wake':
                self.awake_t = self.now()
                self.say('Yes?')
                return
            if intent in ('label_good', 'label_bad'):   # 22/11: always taken, never a task (see INTENTS)
                lab = 'held' if intent == 'label_good' else 'missed'
                self.label_pub.publish(String(data=lab))
                self.get_logger().info(f'grasp label from the user: {lab} ("{rest}")')
                self.say('Okay, marked as taken.' if lab == 'held' else 'Okay, marked as missed.')
                return
            busy = self.busy()
            # A follow / grasp / give command replaces the running task, or one still waiting at HOME; in a grasp or a give
            # (DESCEND .. LIFT, OFFER .. RELEASED) only stop (or the give's own commands).
            if (busy in ('follow', 'grasp', 'give') and intent in ('follow', 'grasp', 'give', 'home')
                    and self.phase not in ('DESCEND', 'PUSH', 'GRIP', 'LIFT', 'OFFER', 'PRESENT', 'RELEASED') and intent != busy):
                self.get_logger().info(f'{busy} in {self.phase}: "{rest}" replaces it')
                busy = None
            # Always taken: "give me" after a grasp (its own end), naming the hand, "say no" outside a grasp (also while giving:
            # handover_manager shakes about the give pose and goes on).
            if intent == 'hand' or (intent == 'no' and self.robot_still()):
                busy = None
            if busy is not None and intent not in ('stop', 'wake') and not (busy == 'follow' and intent == 'grasp') \
                    and not (busy == 'grasp' and intent == 'give' and self.has_object()):
                only = 'stop or grasp' if busy == 'follow' else 'stop'
                self.get_logger().info(f'busy ({busy}): "{rest}" ignored, only {only} now')
                # A pose move ignores other commands silently; any other refused command gets the state and what can be said.
                if intent == busy:
                    self.get_logger().info(f'{intent} again while doing it: the state said')
                    self.say_guide(*self.guide_text(busy))
                elif busy == 'pose' and intent in ('pose', 'home'):
                    # The last pose asked during a pose move is done when the move ends (stop cancels both).
                    self.pose_next = pose_of(rest) or 'home'
                    self.get_logger().info(f'pose {self.pose_next} queued after the move in progress')
                elif intent != 'unknown':
                    self.say_guide(*self.guide_text(busy))
                return
            if intent == 'unknown':
                self.get_logger().info(f'not understood: "{rest}"')
                self.say('Sorry, I did not understand.')
                return
            if intent == 'stop' and getattr(self, 'unplug_timer', None) is not None:
                self.unplug_timer.cancel()   # 25/11: "stop" during the unplug notice: no gesture mode
                self.unplug_timer = None
            if intent == 'stop' and self.teleop:
                self.end_teleop()
            if intent == 'gesture' and getattr(self, 'gesture_blocked', None):   # only when obstacle_distance never answered
                self.get_logger().warn(f'command: gesture refused: blocked since the start ({self.gesture_blocked})')
                self.say('Gesture mode is blocked for this run: the obstacle check failed at start.')
                return
            if intent == 'gesture' and getattr(self, 'cbf_rows', None) is not None and not getattr(self, '_zone_ok', False):
                ok, why = self.zone_clear()
                if not ok:   # 1/12: wait for the space around the arm to be clear (Daniele's distance_gate), up to 10 s
                    self.get_logger().warn(f'cbf check: gesture waits, not clear: {why}')
                    self.say('Something is close to the arm. I will start when it is clear.')
                    if getattr(self, 'zone_timer', None) is not None:
                        self.zone_timer.cancel()
                    t_ask = self.now()

                    def retry():
                        clear, why2 = self.zone_clear()
                        if clear or self.now() - t_ask > 10.0:
                            self.zone_timer.cancel()
                            self.zone_timer = None
                            if not clear:
                                self.get_logger().warn(f'cbf check: gesture not started, still not clear after 10 s: {why2}')
                                self.say('The space around the arm is not clear: gesture mode not started.')
                                return
                            self.get_logger().info(f'cbf check: clear now, gesture starts: {why2}')
                            self._zone_ok = True
                            try:
                                self.handle_text(String(data='franka, gesture'))
                            finally:
                                self._zone_ok = False
                    self.zone_timer = self.create_timer(0.5, retry)
                    return
            if intent == 'stop' and getattr(self, 'zone_timer', None) is not None:
                self.zone_timer.cancel()
                self.zone_timer = None
            if intent == 'gesture' and self.gesture_unplug_s > 0.0 and not getattr(self, '_gesture_go', False) and self.d405_connected():
                # "gesture": the running task stopped now, the gesture mode started gesture_unplug_s later, after a notice to unplug
                # the D405 cable ("stop" cancels).
                if self.has_object() or self.busy_task in ('follow', 'grasp', 'give'):
                    self.handle_text(String(data='stop'))
                if getattr(self, 'unplug_timer', None) is not None:
                    self.unplug_timer.cancel()
                self.get_logger().info(f'command: gesture ("{rest}"): unplug the D405 cable, starting in {self.gesture_unplug_s:.0f} s')
                self.say('Gesture mode in 3 seconds: unplug the D405 cable.')

                def go():
                    self.unplug_timer.cancel()
                    self.unplug_timer = None
                    self._gesture_go = True
                    try:
                        self.handle_text(String(data='franka, gesture'))
                    finally:
                        self._gesture_go = False
                self.unplug_timer = self.create_timer(self.gesture_unplug_s, go)
                return
            if intent == 'inspect':
                # 27/11: over the spot the index finger points at (follow/inspect.py), with the velocity controller as gesture
                if self.has_object() or self.busy_task in ('follow', 'grasp', 'give', 'gesture'):
                    self.handle_text(String(data='stop'))
                self.busy_task = 'inspect'
                self.get_logger().info(f'command: inspect ("{rest}")')
                self.say(SAY['inspect'])
                self.cmd_pub.publish(String(data='inspect'))
                if self.use_poses and self.arm != 'follow':
                    self.cancel_pose()
                    self.switch('follow', lambda: None)
                return
            if intent == 'gesture':
                # Gesture mode: the tracker's hand model on, the command first, then the velocity controller (it starts where the arm is).
                if self.has_object() or self.busy_task in ('follow', 'grasp', 'give'):
                    self.handle_text(String(data='stop'))
                self.teleop = True
                self.teleop_filter.update(None, self.now())
                self.gesture_mode_pub.publish(self.Bool(data=True))
                self.busy_task = 'gesture'
                self.get_logger().info(f'command: gesture ("{rest}")')
                self.cmd_pub.publish(String(data='gesture'))
                if self.use_poses and self.arm != 'follow':
                    self.cancel_pose()
                    self.switch('follow', lambda: None)
                if getattr(self, 'teleop_timer', None) is not None:
                    self.teleop_timer.cancel()
                def check_teleop():   # not in GESTURE within 2 s: handover_manager saw no hand (it needs the open hand to start)
                    self.teleop_timer.cancel()
                    if self.teleop and self.phase != 'GESTURE':
                        self.end_teleop()
                        self.busy_task = None
                        self.say("I can't see your open hand. Hold it up in front of me and say gesture again.")
                self.teleop_timer = self.create_timer(2.0, check_teleop)
                return
            if intent in ('gestures_on', 'gestures_off'):
                self.gestures = intent == 'gestures_on'
                self.gesture_mode_pub.publish(self.Bool(data=self.gestures))
                self.get_logger().info(f'command: gestures {"on" if self.gestures else "off"}')
                self.say('Gestures on. Thumb up starts, fist stops.' if self.gestures else 'Gestures off.')
                return
            if intent == 'status':  # 11/11 (the user: "kuka, mode" tells the mode)
                self.say(self.mode_text())
                return
            side = side_of(rest)
            # The follow node's gripper state from the cameras ('holding') counts as holding too.
            holding = self.has_object()
            if side is not None:  # the hand named: alone, or with a command ("give it to my left hand")
                self.hand_pub.publish(String(data=side))
                self.req_side = side if side in ('left', 'right') else None
                self.get_logger().info(f'hand: {side} ("{rest}")')
                # A hand named without a give lasts hand_request_s, then back to auto.
                if side in ('left', 'right'):
                    if getattr(self, 'side_timer', None) is not None:
                        self.side_timer.cancel()
                    def back_to_auto():
                        self.side_timer.cancel()
                        if self.busy_task != 'give':
                            self.hand_pub.publish(String(data='auto'))
                            self.req_side = None
                            self.get_logger().info('hand request back to auto')
                    self.side_timer = self.create_timer(self.hand_request_s, back_to_auto)
                if intent == 'hand' and holding and side in ('left', 'right'):
                    intent = 'give'  # 11/11, the user: after a grasp "left hand" alone hands the object to the left hand
                if intent == 'give' and side in ('left', 'right'):
                    self.give_side = side  # 18/11: only for this give (back to auto at RELEASED)
                elif intent == 'hand':
                    self.say('Any hand.' if side == 'auto' else f'{side.capitalize()} hand.')
                    return
            if intent == 'no':
                # 24/11 evening (the user): the no only with the robot still, never while it follows, grasps, gives or moves to a pose
                if not self.robot_still():
                    self.get_logger().info(f'command: no ("{rest}") ignored: the robot is moving ({self.phase})')
                    self.say_guide(PHASE_SAY.get(self.phase), GUIDE['no'])
                    return
                self.say_no()
                return
            if intent == 'pose' and not self.use_poses:
                self.get_logger().info(f'command: pose {pose_of(rest)} (pose_server off: not sent)')
                self.say('Poses are off.')
                return
            if intent == 'pose' or (intent == 'home' and self.use_poses):
                name = pose_of(rest) or 'home'
                self.to_poses(lambda: self.go_pose(name))
                return
            if intent == 'stop' and self.use_poses:
                self.cancel_pose()
            if intent in ('stop', 'home', 'pose', 'grasp_off'):
                self.task_on = intent == 'grasp_off' and self.task_on
            if intent == 'stop':
                self.busy_task = None
            if intent == 'resume':
                intent = self.mode
            if intent in ('follow', 'grasp', 'give') and self.d405_missing():
                # Without the D405 grasp, follow and give are refused (the gripper camera sees the object, the grasp and the give).
                verb = {'follow': 'follow', 'grasp': 'grasp', 'give': 'give it back'}[intent]
                self.get_logger().info(f'command: {intent} ("{rest}") refused: the D405 is not connected (no camera_info for 3 s)')
                self.say(f'The gripper camera is not connected. Plug in the D405 cable to {verb}.')
                return
            if intent in ('follow', 'grasp', 'give') and self.world_gripper() == 'unknown':
                # With the gripper state unknown the command waits: on_world runs it once the state is known, or says why after 5 s.
                if self.pending is None:
                    self.say('Checking the gripper.')
                self.pending = (msg, self.now())
                self.get_logger().info(f'command: {intent} waits: gripper state unknown')
                return
            if intent in ('follow', 'grasp', 'give'):   # 20/11: 'give' too (171304 at 153 s: "I have nothing to give" and then the OFFER)
                # Refused for the gripper (closed / empty): NOT sent, nothing starts by itself after the re-arm.
                refusal = self.gripper_refusal(intent)
                if refusal:
                    self.get_logger().info(f'command: {intent} ("{rest}") refused: {refusal} (not sent; say it again after the re-arm)')
                    self.say(refusal)
                    return
            if intent in ('follow', 'grasp', 'give'):
                self.task_on = True
                # A task refused for the gripper is not running yet; it runs from the moment the arm starts it (on_phase).
                self.busy_task = None if self.gripper_refusal(intent) else intent
            if intent in ('follow', 'grasp'):  # a new task: no object in the gripper from before
                self.holding = self.just_grasped = False
            if intent in ('follow', 'grasp', 'give') and self.use_poses and self.arm != 'follow':
                self.cancel_pose()
                self.mode = intent
                # pose_server takes the arm to the start pose slowly first; then the command, then the velocity controller (so it
                # never sees a target left elsewhere).
                self.get_logger().info(f'command: {intent} ("{rest}"): {self.follow_pose} pose, then the velocity controller')

                def start(intent=intent):
                    self.cmd_pub.publish(String(data=intent))
                    self.switch('follow', lambda: None)
                self.go_pose(self.follow_pose, start, quiet=True)
                self.say(self.gripper_refusal(intent) or SAY[intent])
                return
            if intent in ('follow', 'grasp', 'give'):
                self.mode = intent
            elif intent == 'grasp_off' and self.mode == 'grasp':
                self.mode = 'follow'
            self.get_logger().info(f'command: {intent} ("{rest}")')
            self.cmd_pub.publish(String(data=intent))
            refusal = self.gripper_refusal(intent)
            if refusal:
                self.say(refusal)  # the command is sent anyway: handover_manager waits at home (grasp) or does not start (give of nothing)
            else:
                self.say(SAY[intent] if side in (None, 'auto') or intent not in ('give', 'grasp', 'follow')
                         else SAY[intent].rstrip('.') + f', {side} hand.')

        def busy(self):
            """18/11: what is running now (None: nothing, every command is taken): the task, else a pose move."""
            if self.busy_task is not None:
                return self.busy_task
            if self.pose_goal is not None or self.shake_queue:
                return 'pose'
            return None

        def robot_still(self):
            """24/11 evening: the robot still: home or stopped, no pose move running (the no is allowed only then)."""
            return self.phase in ('HOME', 'STOP') and self.pose_goal is None and not self.shake_queue

        def world_gripper(self):
            """The world-state gripper ('armed' | 'closed_empty' | 'closed_object' | 'unknown'), None when handover_manager does not publish it."""
            # an estimator that never ran (a setup without the gripper state): no world state, the old behaviour
            if self.world is None or self.now() - self.world_t > 1.0 or not self.world.get('estimator', True):
                return None
            return self.world.get('gripper')

        def has_object(self):
            """The object in the gripper: the world state (sensors); the old LIFT / RELEASED flag only without it."""
            w = self.world_gripper()
            return (w == 'closed_object') if w is not None else self.holding

        def on_world(self, msg):
            import json
            try:
                w = json.loads(msg.data)
            except ValueError:
                return
            self.world, self.world_t = w, self.now()
            g, ev = w.get('gripper'), w.get('event', '')
            # a command waiting for the state: run as soon as it is known, or dropped (said why) after 5 s
            if self.pending is not None:
                if g != 'unknown':
                    m, _ = self.pending
                    self.pending = None
                    self.handle_text(m)
                elif self.now() - self.pending[1] > 5.0:
                    self.pending = None
                    self.say("I can't see the gripper.")
            # the events of the gripper (docs/STATE_MACHINE.md): said by announce_gripper once stable; here only the unknown warning
            if not ev.startswith('gripper:'):
                return
            new = ev[len('gripper:'):].split('->')[-1]
            if new == 'unknown' and self.now() - self.unknown_said_t > 30.0:
                self.unknown_said_t = self.now()
                self.get_logger().warn('world state: gripper unknown (the gripper state estimator is not running?)')

        def announce_gripper(self):
            w = self.world_gripper()
            if w is None:
                return
            text = self.announcer.update(self.now(), w, self.world.get('phase', self.phase), getattr(self, 'result_kind', None),
                                         self.now() - getattr(self, 'result_t', -1e9))
            if text and not (text.startswith('I dropped') and self.now() - getattr(self, 'give_fail_t', -1e9) <= 4.0):
                self.say(text)

        def gripper_refusal(self, intent):
            """17/11: what to say instead of the usual answer when the gripper cannot do it, or None."""
            st = self.gstate if self.now() - self.gstate_t <= 1.0 else None
            w = self.world_gripper()
            if w is not None:   # 24/11 evening: the world state first
                st = {'armed': 'armed', 'closed_empty': 'empty', 'closed_object': 'holding'}.get(w)
            if st is None:  # no state from handover_manager: the fingers seen on the D405
                recent = [f for t, f in self.fingers if self.now() - t <= 1.0]
                st = 'closed' if len(recent) >= 5 and sum(recent) < 0.8 * len(recent) else None
            # follow / grasp with the gripper closed: only "rearm the gripper first" (the follow waits for the re-arm as the grasp).
            if intent in ('grasp', 'follow') and st in ('empty', 'closed'):
                return 'Rearm the gripper first.'
            if intent == 'give' and st == 'empty':
                return 'I have nothing to give. Rearm the gripper first.'
            if intent == 'give' and st == 'armed':
                return 'I have nothing to give.'
            if intent == 'grasp' and st == 'holding':   # 20/11: the cameras see the object in the gripper
                return 'I already have the object. Hold out your hand to take it.'
            return None

        def go_pose(self, name, then=None, quiet=False):
            """then(): run once the pose is reached (not on a stop or a failure)."""
            if not self.use_poses:
                self.get_logger().info(f'pose {name}: pose_server off (param pose_server)')
                self.say('Poses are off.')
                return
            if not self.pose_client.server_is_ready():
                self.get_logger().warn('pose_server not running (pose.launch.py)')
                self.say('The pose server is not running.')
                return
            self.cancel_pose()
            self.get_logger().info(f'command: pose {name}')
            self.last_pose = name if name != 'shake' else self.last_pose
            if not quiet:  # 11/11: the move to handover before follow / grasp says nothing, only the mode's sentence
                self.say(f'Going to {name}.')
            future = self.pose_client.send_goal_async(self.MoveToPose.Goal(pose_name=name))
            future.add_done_callback(lambda f: self.on_pose_accepted(f, name, then))

        def on_pose_accepted(self, future, name, then=None):
            handle = future.result()
            if handle is None or not handle.accepted:
                self.get_logger().warn(f'pose {name} rejected')
                self.say('I cannot go there.')
                return
            self.pose_goal = handle
            handle.get_result_async().add_done_callback(lambda f: self.on_pose_done(f, name, handle, then))

        def on_pose_done(self, future, name, handle, then=None):
            r = future.result().result
            self.get_logger().info(f'pose {name}: {"reached" if r.success else "not reached"} ({r.message})')
            if self.pose_goal is handle:
                self.pose_goal = None
                if name == 'shake':
                    if r.success:
                        self.next_shake()
                    else:
                        self.shake_queue = []
                    return
                self.say(f'{name.capitalize()} reached.' if r.success else f'{name.capitalize()} not reached.')
                if r.success and then is not None:
                    then()
                nxt, self.pose_next = getattr(self, 'pose_next', None), None
                if nxt:
                    self.to_poses(lambda: self.go_pose(nxt))

        def cancel_pose(self):
            self.shake_queue, self.pose_next = [], None
            if self.pose_goal is not None:
                self.get_logger().info('pose move cancelled')
                self.pose_goal.cancel_goal_async()
                self.pose_goal = None

        def on_js(self, msg):
            pos = dict(zip(msg.name, msg.position))
            from franka_thales_experiments.utils.robot_description import joint_names as _jn
            if all(j in pos for j in _jn()) and self.js_sub is not None:
                self.q = [pos[j] for j in _jn()]
                self.destroy_subscription(self.js_sub)
                self.js_sub = None
                self.say_no(spoken=True)

        def on_cbf_check(self, msg):
            """1/12 (lab: the gesture blocked for whole runs by what happened in the first 3 s, the person plugging the D405, the
            camera's first frames; Daniele's distance_gate waits for the space to be clear instead): the nearest of the gesture's
            safety links over the last 3 s with the arm still, judged when the gesture is asked (zone_clear)."""
            if self.gesture_blocked:
                return
            if self.phase not in ('HOME', 'STOP', '?', None):
                self.cbf_rows = []
                return   # only with the arm still: a moving arm has other distances
            now = self.now()
            self.cbf_t0 = self.cbf_t0 if self.cbf_t0 is not None else now
            near = [(l.robot_link_name, float(l.distance)) for l in msg.links if l.valid and l.robot_link_name in self.cbf_links]
            self.cbf_rows = [r for r in self.cbf_rows if now - r[0] <= 3.0] + [(now, min(near, key=lambda x: x[1]) if near else None)]
            if self.gesture_blocked is None and now - self.cbf_t0 >= 3.0:   # the first reading, for the log (no longer a block)
                self.gesture_blocked = ''
                ok, why = self.zone_clear()
                self.get_logger().info('cbf check: ' + ('ok, ' if ok else 'not clear now (checked again when you ask the gesture): ') + why)

        def zone_clear(self):
            """(clear, text): clear when under 30 % of the last 3 s of messages put link_4 / link_5 / tool0 under the margin."""
            rows = [r for _, r in self.cbf_rows]
            if len(rows) < 10 or self.cbf_rows[-1][0] - self.cbf_rows[0][0] < 2.5:
                return False, 'not enough obstacle distances yet'
            low = [r for r in rows if r is not None and r[1] < self.cbf_margin]
            valid = [r for r in rows if r is not None]
            if len(low) >= 0.3 * len(rows):
                worst = min(low, key=lambda x: x[1])
                return False, f'{worst[0]} at {100 * worst[1]:.1f} cm from an obstacle ({len(low)} of {len(rows)} messages under {100 * self.cbf_margin:.0f} cm)'
            nearest = min((r[1] for r in valid), default=float('nan'))
            return True, f'nearest obstacle {100 * nearest:.1f} cm from the forearm / wrist / gripper ({len(rows)} messages): gesture available'

        def cbf_check_timeout(self):
            if self.gesture_blocked is None and self.cbf_t0 is None and self.now() - self.cbf_start > 40.0:
                self.gesture_blocked = 'no obstacle distances (obstacle_distance not running)'
                self.get_logger().warn(f'cbf check: WARNING {self.gesture_blocked}: gesture blocked for this run')

        def on_wrong_hand(self, msg):
            held = msg.data.strip().lower()
            if self.req_side not in ('left', 'right') or held == self.req_side or self.now() - self.wrong_said_t < 8.0:
                return
            self.wrong_said_t = self.now()
            self.get_logger().info(f'wrong hand: the {held} hand held out, the {self.req_side} one asked')
            if held == 'left':
                self.say('That is your left hand. Please use your right hand.')
            else:
                self.say('That is your right hand. Please use your left hand.')

        def check_controller(self):
            if (self.busy_task not in ('follow', 'grasp', 'give', 'gesture', 'inspect') or self.pose_goal is not None or self.shake_queue
                    or self.phase == 'STOP' or not self.lister.service_is_ready()):
                return

            def listed(future):
                active = {c.name for c in (future.result().controller if future.result() else []) if c.state == 'active'}
                if 'joint_velocity_controller' not in active and 'joint_trajectory_controller' in active \
                        and self.busy_task in ('follow', 'grasp', 'give', 'gesture', 'inspect') and self.pose_goal is None:
                    self.get_logger().warn(f'{self.busy_task}: the trajectory controller is active, not the velocity one: switching')
                    self.arm = 'poses'
                    self.switch('follow', lambda: None)
            self.lister.call_async(self.ListControllers.Request()).add_done_callback(listed)

        def switch(self, to, then):
            """to 'follow' (joint_velocity_controller) or 'poses' (joint_trajectory_controller), then then()."""
            if not self.switch_client.service_is_ready():
                self.get_logger().warn('controller_manager not reachable: no switch')
                self.say('I cannot switch controller.')
                return
            on, off = (('joint_velocity_controller', 'joint_trajectory_controller') if to == 'follow'
                       else ('joint_trajectory_controller', 'joint_velocity_controller'))
            req = self.SwitchController.Request(activate_controllers=[on], deactivate_controllers=[off],
                                                strictness=self.SwitchController.Request.BEST_EFFORT)

            def done(future):
                ok = future.result() is not None and future.result().ok
                self.get_logger().info(f'controller switch to {on}: {"ok" if ok else "FAILED"}')
                if ok:
                    self.arm = to
                    then()
                else:
                    self.say('Controller switch failed.')
            self.switch_client.call_async(req).add_done_callback(done)

        def to_poses(self, then):
            """Run then() with pose_server in charge: from the following, stop it, let the arm settle 0.5 s, switch."""
            if self.arm != 'follow':
                then()
                return
            self.cmd_pub.publish(String(data='stop'))
            timer = None

            def later():
                timer.cancel()
                self.switch('poses', then)
            timer = self.create_timer(0.5, later)

        def say_no(self, spoken=False):
            """The head shake: the wrist turns +shake_deg, -shake_deg and back. Following: handover_manager's own shake (only
            from HOME or STOP, 22/11 also following or giving); else three joint goals of pose_server on joint 6."""
            if not spoken:
                self.say('No.')  # 11/11: the answer at once, also before the joints are known
            if not self.use_poses or self.arm == 'follow':
                self.get_logger().info('command: shake (handover_manager)')
                self.cmd_pub.publish(String(data='shake'))
                return
            if self.q is None:  # the joints first (one message), then say_no again
                if self.js_sub is None:
                    self.js_sub = self.create_subscription(self.JointState, '/NS_1/joint_states', self.on_js, 1)
                return
            import math
            q0, a = list(self.q), math.radians(self.shake_deg)
            self.cancel_pose()
            self.shake_queue = [(q0[:5] + [q0[5] + a], self.shake_s), (q0[:5] + [q0[5] - a], 2.0 * self.shake_s),
                                (q0, self.shake_s)]
            self.get_logger().info('command: say no (wrist shake with pose_server)')
            self.q = None  # fresh joints next time
            self.next_shake()

        def next_shake(self):
            if not self.shake_queue:
                return
            q, duration = self.shake_queue.pop(0)
            goal = self.MoveToPose.Goal(joint_positions=[float(x) for x in q], duration=float(duration))
            future = self.pose_client.send_goal_async(goal)
            future.add_done_callback(lambda f: self.on_pose_accepted(f, 'shake'))

    return VoiceCommands()


def main(args=None):
    from franka_thales_experiments.utils.ros_utils import run_node
    run_node(make_node, args)


if __name__ == '__main__':
    main()
