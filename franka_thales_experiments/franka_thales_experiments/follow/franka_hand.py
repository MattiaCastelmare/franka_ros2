"""The Franka Hand: the FR3's electric parallel gripper, read and commanded by the brain (1/12/2026).

The KUKA has a PASSIVE snap gripper: a node (gripper_state) looks at it with the D405 / D455 nets to know whether it is armed,
fired, and whether an object is in it. The Franka Hand knows its own state: the two finger joints give the opening, and the
brain commands it. So no node and no nets: this mixin of handover_manager reads the finger joints and feeds the brain the same
two signals the KUKA's gripper_state node published, so that the world state (follow/world_state.py), the grasp cycle and the
voice work unchanged:
  * on_fingers(Bool)          the KUKA's /handover/gripper_open_seen: True = open and ready (the KUKA: armed);
  * on_belief(Float32MultiArray) the KUKA's /handover/gripper_belief: [armed, object, P(armed), P(object), ...].
An object is in the hand when the hand was told to close, the fingers stopped moving, and they stopped wider than
hand_empty_width_m (closed on nothing they meet at ~0 mm). The commands: close at the end of the descent (grasp_cycle.grasp_goal),
open again by itself when it closed on nothing (the KUKA's re-arm by hand), and open in a give when the person holds the object
(PRESENT, see hand_step).
"""
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray
from std_srvs.srv import SetBool


class FrankaHandMixin:

    def _init_franka_hand(self, par):
        self.hand_names = list(par('hand_finger_joints'))
        self.hand_open_min = float(par('hand_open_min_width_m'))     # opening of a ready hand (fully open 0.08 m)
        self.hand_empty = float(par('hand_empty_width_m'))           # closed on nothing: narrower than this
        self.hand_settle_s = float(par('hand_settle_s'))             # the fingers still for this long = settled
        self.hand_present_open_s = float(par('hand_present_open_s'))  # give: the hand at the object this long -> open
        self.hand_width, self.hand_width_t, self.hand_moving_t = None, -1e9, -1e9
        self.hand_closed_cmd, self.hand_cmd_t = False, -1e9
        self.hand_cli = self.create_client(SetBool, str(par('hand_service')))
        self.create_subscription(JointState, str(par('hand_joint_states_topic')), self.on_hand_joints, qos_profile_sensor_data)
        self.create_timer(1.0 / 30.0, self.hand_step)
        self.hand_present_since = None
        self.gripper_active = bool(par('gripper_active'))
        self.hand_close_tol = float(par('hand_close_tol_m'))         # the real TCP this near the grasp point ...
        self.hand_close_dwell = float(par('hand_close_dwell_s'))     # ... for this long -> close
        self.hand_close_timeout = float(par('hand_close_timeout_s'))  # close anyway this long after the target arrived

    # -- reading
    def on_hand_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in self.hand_names):
            return
        w = float(sum(pos[n] for n in self.hand_names))
        now = self.now()
        if self.hand_width is None or abs(w - self.hand_width) > 0.0005:
            self.hand_moving_t = now
        self.hand_width, self.hand_width_t = w, now

    def hand_settled(self, now):
        return self.hand_width is not None and now - self.hand_moving_t >= self.hand_settle_s

    def hand_holds(self, now):
        """True: closed on an object; False: closed on nothing or open; None: not known yet (moving, no joints)."""
        if self.hand_width is None or now - self.hand_width_t > 0.5:
            return None
        if not self.hand_closed_cmd:
            return False
        if not self.hand_settled(now):
            return None
        return self.hand_width >= self.hand_empty

    # -- commanding
    def hand_cmd(self, close, why=''):
        if close == self.hand_closed_cmd and self.now() - self.hand_cmd_t < 1.0:
            return
        self.hand_closed_cmd, self.hand_cmd_t = bool(close), self.now()
        self.hand_moving_t = self.now()   # a command = the fingers about to move
        if self.hand_cli.service_is_ready():
            self.hand_cli.call_async(SetBool.Request(data=bool(close)))
        else:
            self.get_logger().warn('Franka Hand service not available', throttle_duration_sec=5.0)
        self.get_logger().info(f'Franka Hand: {"close" if close else "open"}' + (f' ({why})' if why else ''))

    # -- the KUKA's gripper signals, every 1/30 s
    def hand_step(self):
        now = self.now()
        if self.hand_width is None:
            return
        open_ready = (not self.hand_closed_cmd) and self.hand_width >= self.hand_open_min and self.hand_settled(now)
        self.on_fingers(Bool(data=bool(open_ready)))
        held = self.hand_holds(now)
        if held is not None or open_ready:
            a, o = (1, 0) if open_ready else (0, 1 if held else 0)
            self.on_belief(Float32MultiArray(data=[float(a), float(o), float(a), float(o), float(a), float(a), -1.0]))
        # closed on nothing outside a grasp: open again (the KUKA's passive gripper needed a re-arm by hand)
        if self.hand_closed_cmd and held is False and self.phase not in ('DESCEND', 'GRIP'):
            self.hand_cmd(False, 'closed on nothing: ready again')
        # a give: the person's hand at the object, still, for hand_present_open_s -> open (the object is taken)
        if self.phase == 'PRESENT' and self.hand_closed_cmd:
            near = (self.palm_raw is not None and getattr(self, 'p_t', None) is not None
                    and float(np.linalg.norm(self.palm_raw - self.p_t)) <= 0.12 and getattr(self, 'is_still', False))
            self.hand_present_since = (self.hand_present_since or now) if near else None
            if self.hand_present_since is not None and now - self.hand_present_since >= self.hand_present_open_s:
                self.hand_cmd(False, 'give: the hand holds the object')
        else:
            self.hand_present_since = None
