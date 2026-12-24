#!/usr/bin/env python3
"""The person and the perception of the FR3 twin (with mujoco_world.py, the physics and the cameras).

Flow of one run: WAIT (the pipeline ready) -> per trial (objects x trials, each seeded by seed, object, repetition): AWAY (the hand
empty, away) -> TAKE (the object in the hand, the offer chosen: grips of human/grips.py, the hand side alternating, GRASP_SIM_MODE_FOR)
-> COME (to the offer pose of the user's bags) -> GIVE (held there with a random sway; 'grasp' said at each offer) -> the person lets
go when the gripper holds it (not after a closing on nothing) -> LETGO / BACK -> the trial scored (held at the end of the lift, closing time,
aborts, clearance and force on the hand, pushes, motion) -> trials.jsonl and summary.txt in GRASP_SIM_OUT; exits at the end.

What the pipeline sees instead of the real sensors (all with the measured lab errors):
  tracker   /handover/hand_tracking_raw at every main camera frame, one frame late: RTMW on the rendered D455 depth (rtmw_points),
            frames dropped (GRASP_SIM_TRK_DROP), correlated error (GRASP_SIM_TRK_RHO)
  object    /handover/hand_object and object_in_hand's topics: object present, centre, D405 outline
            (the rendered mask with the real detector's errors, GRASP_SIM_REAL_MASK)
  gripper   /NS_1/gripper_controller/set_gripper -> /grasp_sim/gripper (the Franka Hand of the world)
"""

import json
import zlib
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
import importlib
# 1/12/2026: GRASP_SIM_MSGS = the message package of the pipeline under test: franka_msgs (the FR3 executor, default) or
# franka_thales_msgs (franka_thales_experiments, the structure of the KUKA: same fields, other package)
MSGS = os.environ.get('GRASP_SIM_MSGS', 'franka_msgs')
_msg = importlib.import_module(MSGS + '.msg')
GraspPose, HandObjectState, HandTrackingRaw = _msg.GraspPose, _msg.HandObjectState, _msg.HandTrackingRaw
# the phases of handover_manager (the KUKA's brain) read as the FR3 executor's, which the scenario was written for
# 23/12: the brain's own HOLD (the hand taken back: the robot waits) is not the executor's HOLD (the object held and lifted): read as that, the
# person let go of the object with the robot still away (18 trials of 18 with a HOLD before the closing, never in the other 1932)
PHASE_ALIAS = ({'CONFIRM': 'PREGRASP', 'FOLLOW': 'PREGRASP', 'DESCEND': 'APPROACH', 'GRIP': 'CLOSE', 'LIFT': 'HOLD', 'HOLD': 'WAIT'}
               if MSGS == 'franka_thales_msgs' else {})
from geometry_msgs.msg import Point, PoseStamped, Vector3
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

import scene

RAW = HandTrackingRaw
LANDMARKS = (0, 5, 9, 17)
NOISE_M, NORMAL_NOISE_RAD = 0.002, np.radians(3.0)
DETECT_S = 0.25
MIN_PX = 150
TAKE_S, COME_S, AWAY_S, LETGO_S = 0.5, 1.6, 1.5, 0.3
HOME_TOL_M, HOME_WAIT_S = 0.02, 12.0   # 10/12: the next offer with the arm back home (arm_at_home)
FORCE_HOME_S = float(os.environ.get('GRASP_SIM_FORCE_HOME_S', '3.0'))   # 10/12 (the user): after this, the arm put back home by the scene (0 = never)
HOLD_IF_EMPTY_M = 0.004   # finger joints' sum [m] (the opening): under it = closed on nothing
RELEASE_ON_CLOSE_S = float(os.environ.get('GRASP_SIM_RELEASE_ON_CLOSE_S', '0.5'))   # 10/12: the person lets go this long into the closing (0 = at the lift)
DROP_M, DROP_S = 0.06, 0.5  # let-go from an open palm: down 6 cm along -palm normal in 0.5 s, then away
GIVE_TIMEOUT_S = float(os.environ.get('GRASP_SIM_GIVE_TIMEOUT_S', '25.0'))   # 10/12 evening (faster runs): 15 is enough, the grasp must come within 10 s
# 22/12: GRASP_SIM_CMD_STILL=0.7,0.6,...: 'grasp' said this long after the hand is still at the offer, in turn (the lab: 10 of 11 commands with the hand
# still for 0.6 s or more, measured on the runs of 22/12), instead of when the hand sets off
CMD_STILL = [float(x) for x in os.environ.get('GRASP_SIM_CMD_STILL', '').split(',') if x]
CMD_REPEAT_S = 0.5      # 10/12: GRASP_SIM_CMD_EACH_OFFER, the operator repeats "grasp" while the robot waits at HOME (3 s: the person had already withdrawn)
REOFFER_S, BACK_M, BACK_S = 1.5, 0.25, 1.0
STUCK_S = 40.0  # executor not back in HOME this long after a trial: the run ends (arm blocked)
SWAY_M, SWAY_HZ = 0.003, 0.4
# 7/12/2026 (the user: "the twin like the real robot, real tracker and real masks, not perfect"): GRASP_SIM_REAL_MASK=<json>
# applies the real detector's errors measured on the user's 50 hand-drawn lab contours (YOLO11s-seg run11_ep1 with the
# pipeline's active-hand rule: .hand_tmp/h2r/out/mask_error_model_active_c0.5.json, tools/mask_error_model.py) to the perfect
# rendered D405 mask, as the H2R bench (bench.real_mask) does: each detection draws one real case; not found -> no detection;
# recall -> the pixels nearest the outline dropped; precision -> the nearest outside pixels added (the bleed onto the hand
# touching the object; 2D distance here, 3D in the bench). Measured 6/12: found 88 %, IoU p10 0.67.
# 8/12/2026 (realism audit): GRASP_SIM_TRACKER_RTMW=1: the main camera's tracker as the H2R bench's trk=rtmw on the rendered D455
# depth (rtmw_points); GRASP_SIM_TRK_DROP: share of the tracker frames with no output (19/11 lab bag: 25 748 tracker messages for
# 27 926 D455 frames, 92 %, hand-less frames included: 0.05 is an upper bound of the losses with a hand in view)
# 8/12/2026: GRASP_SIM_OBJECT_IN_HAND=1: object_in_hand's outputs for the KUKA-like brain (emulate_oih). OIH_D455_FOUND: share of the
# main camera frames where the D455 crop finds the held object (an assumption, not measured: the D455 detector of the KUKA lab
# confirmed every offer of the 1/12 run); OIH_D405_NOISE_M: noise of the D405 object centre
OIH_D455_FOUND = float(os.environ.get('GRASP_SIM_OIH_D455_FOUND', '0.8'))
OIH_D455_NOISE_M = float(os.environ.get('GRASP_SIM_OIH_D455_NOISE_M', '0'))   # 13/12: per-frame error of the D455 object centre (0: exact)
OIH_D405_NOISE_M = float(os.environ.get('GRASP_SIM_OIH_D405_NOISE_M', '0.005'))
TRK_DROP = float(os.environ.get('GRASP_SIM_TRK_DROP', '0.0'))
TRK_RHO = float(os.environ.get('GRASP_SIM_TRK_RHO', '0.0'))
REAL_MASK = []
if os.environ.get('GRASP_SIM_REAL_MASK'):
    REAL_MASK = [r for r in json.load(open(os.environ['GRASP_SIM_REAL_MASK'])) if not r.get('none')]


def _nearest_pixels(mask, noise, count, outside=False):
    """Match scipy EDT and the original full sort on the D405 grid."""
    # The foreground and a one-pixel border suffice for the inside EDT.
    # For additions, any pixel beyond the crop costs at least margin + 1
    # (noise is nonnegative). Fall back if the cutoff reaches that bound.
    x, y, w, h = cv2.boundingRect((~mask if outside else mask).view(np.uint8))
    margin = 1 + (max(8, int(count / max(w + h, 1))) if outside else 0)
    if w and h and max(mask.shape) <= 1024:
        left, top = max(x - margin, 0), max(y - margin, 0)
        region = np.s_[top:y + h + margin, left:x + w + margin]
        part = mask[region]
        if part.size < mask.size * .8:
            selected = _pixel_order(part, noise[region], count, outside, margin)
            if selected is not None:
                rows, cols = np.divmod(selected, part.shape[1])
                return (rows + top) * mask.shape[1] + cols + left
    return _pixel_order(mask, noise, count, outside)


def _pixel_order(mask, noise, count, outside, margin=None):
    idx = np.flatnonzero(mask)
    if count >= len(idx) and margin is not None and outside:
        return None
    if count >= len(idx):
        return idx
    if mask.all() or max(mask.shape) > 1024:
        from scipy import ndimage
        dist = ndimage.distance_transform_edt(mask).ravel()[idx]
    else:
        # Squared pixel distances are integers. Recover the double-precision
        # square roots before adding noise, including at the frame boundary.
        d = cv2.distanceTransform(mask.view(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
        pixels = d.ravel()[idx].astype(float)
        dist = np.sqrt(np.rint(pixels * pixels))
    jitter = noise.ravel()[idx]
    score = dist * (1. + jitter) if outside else dist + jitter
    order = np.argpartition(score, count - 1)
    cutoff = score[order[count - 1]]
    if margin is not None and outside and cutoff >= margin + 1:
        return None
    if np.count_nonzero(score == cutoff) > 1:
        if margin is not None and outside:
            return None
        order = np.argsort(score)
    return idx[order[:count]]


def real_mask_2d(mask, rng):
    """Keep the original detector error distribution and RNG state."""
    r = REAL_MASK[int(rng.integers(len(REAL_MASK)))]
    if not r['found']:
        return None
    gt = mask > 0
    k = int(gt.sum())
    noise = rng.uniform(0, 1.5, gt.shape)
    out = gt.copy()
    n_drop = int(round((1.0 - r['recall']) * k))
    if n_drop > 0:
        out.flat[_nearest_pixels(gt, noise, n_drop)] = False
    kept = int(out.sum())
    n_add = int(round(kept * (1.0 / max(r['precision'], 0.2) - 1.0)))
    if n_add > 0 and kept:
        noise = rng.uniform(0, .3, gt.shape)
        out.flat[_nearest_pixels(~gt, noise, n_add, outside=True)] = True
    return out.astype(np.uint8) * 255


SLIP_M = 0.03
# 13/12/2026 robot-to-human (GRASP_SIM_R2H=1): after a held grasp the person holds out the EMPTY hand, palm up, where the object was
# offered; when the robot presents the object (brain PRESENT) the hand takes it after R2H_REACT_S (a person's reaction, ~0.3-0.5 s) and
# pulls it R2H_PULL_M towards the body in R2H_PULL_S (min-jerk); in the last R2H_NOTAKE_N hand-overs the hand is held out but never takes
# (the robot must not let go). Scored: given / dropped / released without a take / not released, time from the take to the opening,
# the peak external force on the robot, how far the arm followed the pull.
AUDIT_WITHDRAWAL = (os.environ.get('GRASP_SIM_STRICT_CONTACT') == '1' and os.environ.get('GRASP_SIM_LOCKSTEP') == '1')
R2H = os.environ.get('GRASP_SIM_R2H', '0') == '1'
R2H_REACT_S, R2H_PULL_M, R2H_PULL_S = 0.4, 0.10, 0.8
R2H_TRACE = os.environ.get('GRASP_SIM_R2H_TRACE') == '1'   # 24/12: the force and the motions from the take on, in the trial's result
R2H_NOTAKE_N, R2H_WAIT_S, R2H_GIVEN_S = int(os.environ.get('GRASP_SIM_R2H_NOTAKE', '2')), 15.0, 1.0   # the last R2H_NOTAKE_N hand-overs of a run: the hand never takes
R2H_TOUCH_N = 15.0   # 13/12 night (R2C7 t7: the reaching hand drove into the gripper at 1238 N): a person stops the reach on touching
MULTI_PIECE = os.environ.get('GS_MULTI_PIECE', '0') == '1'  # object outline with all its pieces (see detect)
PRESERVE_HOLES = os.environ.get('GS_PRESERVE_HOLES', '0') == '1'
EMPTY_WIDTH_M = 0.002
# 22/12: a 2 mm strip gripped by both fingers (1.9 mm) was 'closed on nothing' for the simulated person, who never let go while the arm
# pulled (up to 70 N). A person feels the pull whatever the thickness. 1 = held when both fingers press the object >= PINCH_HELD_N,
# or by the width as before; 0 = the width only
CONTACT_HELD = os.environ.get('GRASP_SIM_CONTACT_HELD', '0') == '1'
PINCH_HELD_N = 10.0
ON_OBJECT_M = 0.01
PAD_CENTRE_M = 0.0185  # Franka hand: TCP 0.1034 m from the flange, finger pads 0.058-0.112 m
DRIFT_AGES = ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0))
COUNTERS = ('d405', 'published', 'near hand', 'palm side', 'collision', 'off object', 'filtered', 'no grasp')
# 12/12: the run starts at grasp_sim's own first 'waiting for' report (10 s of wall time): that /rosout line holds every token
READY = ('awaited: grasp node', 'awaited: brain', 'awaited: planner')
NEAR = ('PREGRASP', 'APPROACH', 'CLOSE', 'HOLD')


def stamp_s(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def min_jerk(p0, p1, s):
    s = float(np.clip(s, 0.0, 1.0))
    return p0 + (p1 - p0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)


def pad_clearance(pads, bones, p, R):
    """Minimum gap for all pad/bone pairs, using the clamped segment projections."""
    a0, a1 = np.asarray(pads).transpose(1, 0, 2)[:, :, None, :]
    b0, b1, radii = zip(*bones)
    b0, b1 = np.asarray([b0, b1]) @ R.T + p
    d1, d2, r = a1 - a0, b1 - b0, a0 - b0

    def dot(u, v):
        return np.einsum('...i,...i->...', u, v)

    a, e, f, c, b = dot(d1, d1), dot(d2, d2), dot(d2, r), dot(d1, r), dot(d1, d2)
    denom = a * e - b * b
    s = np.divide(b * f - c * e, denom, out=np.zeros_like(denom), where=denom > 1e-12)
    np.clip(s, 0., 1., out=s)
    raw = np.divide(b * s + f, e, out=np.zeros_like(s), where=e > 0.)
    t = np.clip(raw, 0., 1.)
    s = np.where((t != raw) | (e == 0.), np.clip((t * b - c) / a, 0., 1.), s)
    gaps = np.linalg.norm(a0 + s[..., None] * d1 - b0 - t[..., None] * d2, axis=-1)
    return float(np.min(gaps - .010 - radii))


SWAY_SPREAD = float(os.environ.get('GRASP_SIM_SWAY_SPREAD', '0'))  # log-normal spread of the sway std per trial (see sway_at)

class GraspSim(Node):

    def __init__(self):
        super().__init__('grasp_sim')
        objects = self.declare_parameter('objects', ','.join(o for o in scene.OBJECTS if not scene.OBJECTS[o].get('table_only'))
                                         ).value.split(',')
        trials = int(self.declare_parameter('trials', 3).value)
        # Hands23 on the D405: one detection every detect_s, on a frame detect_lag_s old (laptop: 0.25 / 0.25;
        # 5090 with the fast Hands23 of .hand_tmp/grasp_fast: ~0.1 / 0.075)
        self.detect_s = float(self.declare_parameter('detect_s', DETECT_S).value)
        self.detect_lag_s = float(self.declare_parameter('detect_lag_s', DETECT_S).value)
        self.tcp_last = None                # (position, rotation) of the TCP, motion metrics
        self.seed = int(self.declare_parameter('seed', 0).value)
        self.sway_m = float(self.declare_parameter('sway_m', SWAY_M).value)    # the giving hand's sway: amplitude [m] and frequency
        self.sway_hz = float(self.declare_parameter('sway_hz', SWAY_HZ).value)
        self.rng = np.random.default_rng(self.seed)
        self.plan = [o for _ in range(trials) for o in objects]
        self.offer_pub = self.create_publisher(String, '/grasp_sim/offer', 10)
        # 9/12/2026: the handover manager waits for a new command after each grasp (Franka Hand ready,
        # as in the lab, where the operator says "Franka, grasp" for each object). GRASP_SIM_CMD_EACH_OFFER=1: the person says
        # 'grasp' (/handover/command) at every new offer, so the trials after the first are not left at HOME.
        self.cmd_pub = self.create_publisher(String, '/handover/command', 10)
        # 2/12: the world's choice of the hand (the left one mirrored): the perception follows it
        self.create_subscription(String, '/grasp_sim/offer', self.on_world_offer, 10)
        self.out_dir = os.path.join(os.environ.get('GRASP_SIM_OUT') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '.hand_tmp', 'grasp_sim'),
                                    time.strftime('%Y%m%d_%H%M%S') + f"_d{os.environ.get('ROS_DOMAIN_ID', '0')}_{os.getpid()}")  # 1/12: GRASP_SIM_OUT (gemello del lab: risultati/sim)
        os.makedirs(self.out_dir, exist_ok=True)
        self.points = {p: scene.hand_points(p) for p in scene.POSTURES}
        self.bones = {p: scene.hand_capsules(p) + [(self.points[p][0], self.points[p][9], 0.012),
                                                   (self.points[p][5], self.points[p][17], 0.012)]
                      for p in scene.POSTURES}

        self.ready = set()
        self.phase, self.reason, self.phase_t = 'HOME', '', 0.0
        self.state, self.state_t = 'WAIT', None
        self.trial, self.results = None, []
        self.motion = None          # (t0, duration, p0, p1, R)
        self.hand = None            # (position, rotation) commanded now
        self.held, self.close = '', False
        self.history = deque(maxlen=200)    # (t, position, rotation, held) of the hand, 2 s
        self.masks = deque(maxlen=30)       # (stamp, D405 object mask)
        self.detection, self.detect_t = None, -np.inf
        self.pending = None                 # tracker frame published at the next one
        self.fingers = np.full(2, scene.FINGER_OPEN_M)
        self.wait_logged = 0.0
        self.grasps = 0
        self.last_grasp_obj = None
        self.q_last = None
        self.source = None                  # source_stamp of the last new grasp
        self.counted = None                 # object the grasp pose node's counters go to
        self.per_object = {o: dict.fromkeys(COUNTERS + ('new grasps', 'on object'), 0) for o in objects}
        self.first_local = None             # (source, grasp in the object frame at its cycle's frame)
        self.drift = {o: {b: [] for b in DRIFT_AGES} for o in objects}  # [mm] by age bin

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.raw_pub = self.create_publisher(HandTrackingRaw, '/handover/hand_tracking_raw', 10)
        self.obj_pub = self.create_publisher(HandObjectState, '/handover/hand_object', 10)
        self.hand_pub = self.create_publisher(PoseStamped, '/grasp_sim/hand_target', 10)
        self.held_pub = self.create_publisher(String, '/grasp_sim/held', 10)
        self.gripper_pub = self.create_publisher(Bool, '/grasp_sim/gripper', 10)
        self.park_pub = self.create_publisher(Empty, '/grasp_sim/park', 10)
        if R2H:
            from geometry_msgs.msg import WrenchStamped
            self.r2h_pub = self.create_publisher(Bool, '/grasp_sim/r2h_grab', 10)
            self.f_ext = 0.0
            self.create_subscription(WrenchStamped, '/NS_1/franka_robot_state_broadcaster/external_wrench_in_base_frame',
                                     lambda m: setattr(self, 'f_ext', float(np.linalg.norm([m.wrench.force.x, m.wrench.force.y,
                                                                                            m.wrench.force.z]))), qos_profile_sensor_data)
            if R2H_TRACE:
                self.f_vec = [0.0] * 3
                self.create_subscription(WrenchStamped, '/NS_1/franka_robot_state_broadcaster/external_wrench_in_base_frame',
                                         lambda m: setattr(self, 'f_vec', [m.wrench.force.x, m.wrench.force.y, m.wrench.force.z]), qos_profile_sensor_data)
        self.arm_home_pub = self.create_publisher(Empty, '/grasp_sim/arm_home', 10)
        self.create_service(SetBool, '/NS_1/gripper_controller/set_gripper', self.on_gripper)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_frame, qos_profile_sensor_data)
        self.create_subscription(Image, '/d405/d405/object_mask', self.on_mask, qos_profile_sensor_data)
        # 12/12: the hand-object net's hands mask on the D405 as object_in_hand publishes it (half size, mono8, the frame's
        # stamp), with the detector's errors (GRASP_SIM_REAL_MASK's model, measured on objects: an assumption for the hand)
        self.hands_out = self.create_publisher(Image, '/handover/d405_hands_mask', 5)
        self.create_subscription(Image, '/d405/d405/hands_mask', self.on_hands_mask, qos_profile_sensor_data)
        from std_msgs.msg import Int8
        from geometry_msgs.msg import PointStamped
        self._Int8, self._PS = Int8, PointStamped
        self.oih_pub = {k: self.create_publisher(Int8, f'/handover/{k}', 10) for k in ('d405_hold', 'd455_hold')}
        self.oih_pt = {k: self.create_publisher(PointStamped, f'/handover/{k}', 10) for k in ('d405_object', 'd405_hand')}
        self.oih_d455 = self.create_publisher(HandObjectState, '/handover/d455_object', 10)
        self._oih_det_t = -1.0
        self.main_depth = deque(maxlen=6)
        self.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw', self.on_main_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/handover/grasp_phase', self.on_phase, 10)
        self.create_subscription(String, '/grasp_sim/reflex', self.on_reflex, 10)   # 15/11: the FR3 firmware stopped the robot
        # 2/12 (GRASP_SIM_PHYSICS of mujoco_world.py): the robot-hand contact force, its maximum in the trial (hand_force_max_n)
        self.create_subscription(Float64MultiArray, '/grasp_sim/hand_force', self.on_hand_force, 10)
        # 2/12: the world's physical hand (GRASP_SIM_PHYSICS): the perception sees the hand where it is, not where it was commanded
        self.hand_actual = None
        # 2/12: the 21 landmarks of the world's visible hand (the skin hand), hand frame: the tracker and the clearance use them
        self.live_pts = None
        self.create_subscription(Float64MultiArray, '/grasp_sim/hand_points',
                                 lambda m: setattr(self, 'live_pts', (float(m.data[63]), np.array(m.data[:63]).reshape(21, 3))), 10)
        self.create_subscription(Float64MultiArray, '/grasp_sim/hand_actual',
                                 lambda m: setattr(self, 'hand_actual', (self.now(), np.array(m.data[:3]), scene.quat_matrix(m.data[3:7]))), 10)
        self.create_subscription(GraspPose, '/handover/grasp_pose', self.on_grasp, 10)
        self.create_subscription(PoseStamped, '/handover/grasp_lock', self.on_lock, 10)
        self.create_subscription(JointState, '/NS_1/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Log, '/rosout', self.on_log, QoSProfile(
            depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rate_stats = dict(t0=time.monotonic(), frames=0, sent=0, nohist=0, none=0, ms=0.0)
        self.create_timer(0.01, self.tick)
        self.get_logger().info(f'{len(self.plan)} hand-overs ({", ".join(objects)}), waiting for the pipeline')

    # ------------------------------------------------------------ inputs
    def on_log(self, msg):
        self.ready.update(k for k in READY if k in msg.msg and 'not available' not in msg.msg)
        if msg.name == 'grasp_pose' and 'last 5 s:' in msg.msg and self.counted in self.per_object:
            # Timing fields can also contain "collision"; only accept integer counters.
            fields = (item.rsplit(' ', 1) for item in msg.msg.split('last 5 s: ', 1)[1].split(', '))
            counts = {parts[0]: int(parts[1]) for parts in fields
                      if len(parts) == 2 and parts[0] in COUNTERS and parts[1].isdigit()}
            for k in COUNTERS:
                self.per_object[self.counted][k] += int(counts.get(k, 0))

    def on_gripper(self, request, response):
        self.close = bool(request.data)
        response.success = True
        return response

    def on_phase(self, msg):
        phase, _, reason = msg.data.partition('|')
        phase = PHASE_ALIAS.get(phase, phase)
        self.phase, self.reason, self.phase_t = phase, reason, self.now()
        if self.trial is None:
            return
        t = self.now()
        self.trial['phases'].append((round(t - self.trial['t0'], 2), phase, reason))
        if reason:
            self.trial['aborts'].append(reason)
        if phase == 'RETURN':
            self.trial['returns'] += 1
        if phase == 'PREGRASP' and 'start_s' not in self.trial and self.trial.get('arrive_t'):
            self.trial['start_s'] = round(t - self.trial['arrive_t'], 2)
        if phase == 'CLOSE':
            # A retry cannot inherit the opening measured during a previous lift.
            self.trial.pop('width_mm', None)
            self.trial.pop('lift_s', None)
            self.trial['close_s'] = round(t - self.trial['give_t'], 2) if self.trial.get('give_t') else None
            self.trial['close_cmd_s'] = round(t - self.trial['cmd_t'], 2) if self.trial.get('cmd_t') else None
            tcp, obj = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
            if tcp is not None and obj is not None:
                self.trial['tcp_object_cm'] = round(100 * float(np.linalg.norm(tcp[0] - obj[0])), 1)
                # 3/11: where the gripper closed against the last grasp pose received, both in the object frame (position,
                # rotation matrix rows): execution error of the chain, and the grasp to replay in the training env
                self.trial['tcp_obj'] = [np.round(obj[1].T @ (tcp[0] - obj[0]), 4).tolist(),
                                         np.round(obj[1].T @ tcp[1], 4).tolist()]
                self.trial['grasp_obj'] = self.last_grasp_obj
                hand = self.hand
                if hand is not None:
                    self.trial['hand_obj'] = [np.round(obj[1].T @ (hand[0] - obj[0]), 4).tolist(),
                                              np.round(obj[1].T @ hand[1], 4).tolist()]
        if phase == 'HOLD':
            if self.trial.get('give_t') is not None and self.trial.get('close_s') is not None:
                self.trial['lift_s'] = round(t - self.trial['give_t'], 3)
            self.trial['width_mm'] = round(1000 * float(self.fingers.sum()), 1)
            self.trial['pinch_n'] = round(float(getattr(self, 'pinch_n', 0.0)), 1)

    def on_lock(self, msg):
        """10/11: the grasp the executor closes on (its lock at the CLOSE), in the object frame: tcp_obj against it = execution error."""
        o = self.pose('grasp_sim_object')
        if o is not None and self.trial is not None:
            q = msg.pose.orientation
            g = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            self.trial['lock_obj'] = [np.round(o[1].T @ (g - o[0]), 4).tolist(),
                                      np.round(o[1].T @ scene.quat_matrix((q.w, q.x, q.y, q.z)), 4).tolist()]
            if self.phase in ('HOME', 'PREGRASP'):  # the lock as it was taken (the executor publishes it again at the CLOSE)
                self.trial['lock0_obj'] = self.trial['lock_obj']

    def on_grasp(self, msg):
        self.grasps += 1
        o = self.pose('grasp_sim_object')
        if o is not None:
            q = msg.pose.orientation
            g = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            self.last_grasp_obj = [np.round(o[1].T @ (g - o[0]), 4).tolist(),
                                   np.round(o[1].T @ scene.quat_matrix((q.w, q.x, q.y, q.z)), 4).tolist(),
                                   round(float(msg.width), 4)]
            # 14/12/2026 night: every grasp's offset from the object's origin ALONG THE FINGER AXIS (what puts a finger on the edge of a
            # wide object) against the TCP's distance from the object (the D405's range): where the error comes from
            tcp_ = self.pose('fr3_hand_tcp')
            if self.trial is not None and tcp_ is not None:
                y_ = scene.quat_matrix((q.w, q.x, q.y, q.z))[:, 1]
                self.trial.setdefault('pad_err', []).append((round(100 * float(np.linalg.norm(tcp_[0] - o[0])), 1),
                                                             round(100 * float((g - o[0]) @ y_), 2)))
        if self.trial is not None:
            self.trial['grasps'] += 1
        source = (msg.source_stamp.sec, msg.source_stamp.nanosec)
        obj = self.pose('grasp_sim_object')
        if self.counted not in self.per_object or obj is None:
            return
        local = obj[1].T @ (np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]) - obj[0])
        if source == self.source:
            age = stamp_s(msg) - (source[0] + 1e-9 * source[1])
            if self.first_local is not None and self.first_local[0] == source and self.held:  # not once let go
                for b in DRIFT_AGES:
                    if b[0] <= age < b[1]:
                        self.drift[self.counted][b].append(1000 * float(np.linalg.norm(local - self.first_local[1])))
            return
        self.first_local = (source, local)
        self.source = source  # a new grasp: its centre against the object's surface
        q = msg.pose.orientation
        p = (np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
             - PAD_CENTRE_M * scene.quat_matrix((q.w, q.x, q.y, q.z))[:, 2])
        stats = self.per_object[self.counted]
        stats['new grasps'] += 1
        stats['on object'] += scene.object_distance(self.counted, obj[1].T @ (p - obj[0])) <= ON_OBJECT_M

    def _fingers_moving(self, t):
        """12/12 GRASP_SIM_HOLD_IF_EMPTY: the opening changed more than 0.5 mm in the last 0.1 s (sim) = still closing."""
        w = float(self.fingers.sum())
        hist = self._fhist = [x for x in getattr(self, '_fhist', []) if t - x[0] <= 0.1] + [(t, w)]
        return max(x[1] for x in hist) - min(x[1] for x in hist) > 0.0005 or t - hist[0][0] < 0.05

    def on_joints(self, msg):
        index = {n: i for i, n in enumerate(msg.name)}
        if all(n in index for n in scene.FINGERS):
            self.fingers = np.array([msg.position[index[n]] for n in scene.FINGERS])
        q = np.array([msg.position[index[n]] for n in scene.JOINTS]) if all(n in index for n in scene.JOINTS) else None
        tr = self.trial
        if q is not None and tr is not None and self.phase in ('PREGRASP', 'APPROACH') and self.q_last is not None:
            step = np.abs(q - self.q_last)
            tr['arm_travel_rad'] = round(tr.get('arm_travel_rad', 0.0) + float(step[:6].sum()), 3)
            tr['wrist_travel_rad'] = round(tr.get('wrist_travel_rad', 0.0) + float(step[6]), 3)
            tr['max_joint_change_rad'] = round(max(tr.get('max_joint_change_rad', 0.0),
                                                   float(np.abs(q[:6] - np.array(scene.Q_HOME[:6])).max())), 3)
        self.q_last = q

    def sway_at(self, t):
        """Random sway of the giving hand: Ornstein-Uhlenbeck per axis, stationary std sway_m, correlation time 1 / (2 pi sway_hz)
        (0.4 Hz -> 0.4 s), a new sequence for every trial and seed (a real hand is not periodic)"""
        tau = 1.0 / (2.0 * np.pi * max(self.sway_hz, 1e-3))
        if getattr(self, '_ou_trial', None) != (self.trial or {}).get('n'):
            self._ou_trial, self._ou_t = (self.trial or {}).get('n'), t
            self._ou_rng = np.random.default_rng([self.seed, (self.trial or {}).get('key', (self.trial or {}).get('n', 0)), 3])
            # GRASP_SIM_SWAY_SPREAD (10/11, the user: the noise of the 9/11 lab bag, not more): the sway's std of each trial is
            # sway_m x exp(spread x N(0, 1)), at most 3 x sway_m. Bag bag_vari_171050 (21 still segments, 30 s, bag_noise.py):
            # palm peak-to-peak over 2 s median 3.8 mm, p90 10.8 mm, 0.55 Hz; a fixed 4 mm gives 9.4 / 13.1 mm, sway_m 0.0015 with
            # spread 0.7 gives 3.5 / 9.1 mm
            self._ou_sigma = self.sway_m * min(3.0, float(np.exp(SWAY_SPREAD * self._ou_rng.normal()))) if SWAY_SPREAD > 0 else self.sway_m
            if self.trial is not None:
                self.trial['sway_mm'] = round(1000 * self._ou_sigma, 2)
            self._ou = self._ou_rng.normal(0.0, self._ou_sigma, 3)
        dt = max(0.0, t - self._ou_t)
        self._ou_t = t
        a = np.exp(-dt / tau)
        self._ou = a * self._ou + np.sqrt(1.0 - a * a) * self._ou_sigma * self._ou_rng.normal(size=3)
        return self._ou

    def on_main_depth(self, msg):
        self.main_depth.append((stamp_s(msg), np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)))

    def rtmw_points(self, pts, t):
        """8/12/2026 (realism, GRASP_SIM_TRACKER_RTMW=1): the lab tracker on the main camera (franka_thales_experiments hand_tracker:
        RTMW's 2D keypoint + the aligned depth AT THAT PIXEL), as the H2R bench's trk=rtmw (hand_complete.rtmw): a hidden
        keypoint (the rendered depth more than 1.5 cm in front of it) gets 4 px of 2D noise and the depth of the surface in front
        (the object, the other fingers), a visible one 1.5 px and the skin's depth; a pixel with no depth takes the median of the
        others; + 2 mm. None: dropped this frame (GRASP_SIM_TRK_DROP) or no depth image."""
        if not self.main_depth or self.rng.uniform() < TRK_DROP:
            return None
        ts, z = min(self.main_depth, key=lambda m: abs(m[0] - t))
        if abs(ts - t) > 0.05:
            return None
        cam = scene.CAMERAS['main']
        Rc, tc = cam['pose']
        w, h = cam['size']
        f = cam['f']
        C = (pts - tc) @ Rc
        if np.any(C[:, 2] < 0.1):
            return None
        zp = C[:, 2]
        u0, v0 = f * C[:, 0] / zp + w / 2.0, f * C[:, 1] / zp + h / 2.0
        ui = np.clip(np.round(u0).astype(int), 0, w - 1)
        vi = np.clip(np.round(v0).astype(int), 0, h - 1)
        zr = z[vi, ui].astype(float) / 1000.0
        hidden = (zr > 0) & (zr < zp - 0.015)
        sig = np.where(hidden, 4.0, 1.5)
        # 9/12: the network's 2D error is correlated from frame to frame (an AR(1) of coefficient TRK_RHO, the same spread): the
        # lab bag of 1/12 gives a still palm's raw frame-to-frame speed of 0.12 m/s median (0.35 p90), independent draws ~3 x that
        e = getattr(self, '_rtmw_e', None)
        if e is None or e.shape != (len(pts), 2) or TRK_RHO <= 0.0:
            e = self.rng.normal(0, 1, (len(pts), 2))
        else:
            e = TRK_RHO * e + np.sqrt(1.0 - TRK_RHO ** 2) * self.rng.normal(0, 1, (len(pts), 2))
        self._rtmw_e = e
        u = u0 + e[:, 0] * sig
        v = v0 + e[:, 1] * sig
        ui = np.clip(np.round(u).astype(int), 0, w - 1)
        vi = np.clip(np.round(v).astype(int), 0, h - 1)
        # 9/12: as the lab tracker, each keypoint's depth is the median of a 5 x 5 patch (one pixel took the rendered depth noise,
        # ~4 mm at 1.4 m, whole into the palm at every frame)
        zo = np.zeros(len(pts))
        for k_ in range(len(pts)):
            patch = z[max(0, vi[k_] - 2):vi[k_] + 3, max(0, ui[k_] - 2):ui[k_] + 3].astype(float) / 1000.0
            patch = patch[patch > 0]
            zo[k_] = float(np.median(patch)) if patch.size else 0.0
        good = zo > 0
        if not good.any():
            return None
        zo[~good] = np.median(zo[good])
        # 9/12: as the lab tracker (franka_thales_experiments hand_tracker, landmarks_3d): a depth more than 10 cm from the hand's
        # median takes the median (a keypoint on the background read the floor 2-3 m away: the palm jumped metres from frame to frame)
        med = float(np.median(zo))
        zo = np.where(np.abs(zo - med) > 0.10, med, zo)
        # and the palm landmarks (wrist, MCP 5 9 13 17) on the palm surface's common depth, each within +-3 cm of it (palm_depth_region)
        pl = [0, 5, 9, 13, 17]
        # the palm surface's depth: the median of the pixels inside wrist + MCPs (palm_region_depth), +-4 cm around the first median
        poly = np.c_[u[pl], v[pl]]
        x0_, y0_ = np.clip(np.floor(poly.min(0)).astype(int), 0, [w - 1, h - 1])
        x1_, y1_ = np.clip(np.ceil(poly.max(0)).astype(int) + 1, 1, [w, h])
        reg = z[y0_:y1_, x0_:x1_].astype(float).ravel() / 1000.0
        reg = reg[(reg > 0.1) & (reg < 3.0)]
        zp_ = float(np.median(zo[pl]))
        if reg.size >= 30:
            r0 = float(np.median(reg))
            reg = reg[np.abs(reg - r0) <= 0.04]
            if reg.size >= 30:
                zp_ = float(np.median(reg))
        zo[pl] = zp_ + np.clip(zo[pl] - zp_, -0.03, 0.03)
        e3 = getattr(self, '_rtmw_e3', None)
        if e3 is None or e3.shape != (len(pts), 3) or TRK_RHO <= 0.0:
            e3 = self.rng.normal(0, 1, (len(pts), 3))
        else:
            e3 = TRK_RHO * e3 + np.sqrt(1.0 - TRK_RHO ** 2) * self.rng.normal(0, 1, (len(pts), 3))
        self._rtmw_e3 = e3
        Cn = np.c_[(u - w / 2.0) * zo / f, (v - h / 2.0) * zo / f, zo] + 0.002 * e3
        self.trk_hidden = int(hidden.sum())
        return tc + Cn @ Rc.T

    def on_hands_mask(self, msg):
        m = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
        if REAL_MASK and m.any():
            if not hasattr(self, '_hands_rng'):
                self._hands_rng = np.random.default_rng(12345)   # its own stream: the rest of the run as without it
            m = real_mask_2d(m, self._hands_rng)
            if m is None:
                return   # not found
        out = np.ascontiguousarray(m[::2, ::2])
        self.hands_out.publish(Image(header=msg.header, height=out.shape[0], width=out.shape[1], encoding='mono8', step=out.shape[1],
                                     data=out.tobytes()))

    def on_mask(self, msg):
        self.masks.append((stamp_s(msg), np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)))

    # ------------------------------------------------------------ perception (ground truth)
    def on_frame(self, info):
        """Main camera frame: the tracker output of the previous frame goes out now (RTMW latency)."""
        if self.pending is not None:
            for msg in self.pending:
                (self.raw_pub if isinstance(msg, HandTrackingRaw) else self.obj_pub).publish(msg)
        self.pending = None
        t = stamp_s(info)
        past = min(self.history, key=lambda h: abs(h[0] - t), default=None)
        if past is None or abs(past[0] - t) > 0.05:
            return
        _, p, R, held = past
        posture = scene.hand_posture(held) if held else self.posture()
        lp = self.live_pts
        local = lp[1] if (lp is not None and abs(lp[0] - t) < 0.1) else self.points[posture]   # the visible hand's own points
        pts = p + local @ R.T
        pr = self.rtmw_points(pts, t)
        if pr is None:
            return   # the tracker gave nothing this frame
        pts = pr
        noisy = pts[list(LANDMARKS)]
        axis = self.rng.normal(0.0, 1.0, 3)
        n = R[:, 2] + np.tan(self.rng.normal(0.0, NORMAL_NOISE_RAD)) * np.cross(R[:, 2], axis) / np.linalg.norm(axis)
        n /= np.linalg.norm(n)
        raw = RAW(header=info.header, tracking_state=RAW.TRACKING_FULL, landmark_ids=list(LANDMARKS),
                  positions=[Point(x=float(a), y=float(b), z=float(c)) for a, b, c in noisy], valid=[True] * 4,
                  measurement_type=[RAW.DIRECT] * 4, handedness=RAW.HAND_RIGHT, handedness_score=1.0,
                  palm_plane_valid=True, palm_plane_normal=Vector3(x=n[0], y=n[1], z=n[2]),
                  palm_anchor_cross=Vector3(x=n[0], y=n[1], z=n[2]),
                  hand_points=[Point(x=float(a), y=float(b), z=float(c)) for a, b, c in pts])
        raw.header.frame_id = 'base'

        obj = HandObjectState(header=raw.header, physical_hand=RAW.HAND_RIGHT, valid=True, object_present=bool(held))
        if held:
            o = self.pose('grasp_sim_object')
            if o is not None:
                obj.object_centroid_3d = Point(x=float(o[0][0]), y=float(o[0][1]), z=float(o[0][2]))
            obj.object_confidence = 1.0
            dims = np.array(scene.OBJECTS[held]['dimensions'], float)
            obj.dimensions = Vector3(**dict(zip('xyz', map(float, dims))))
            self.detect(t)
            if self.detection is not None:
                obj.gripper_camera = True
                det_t, contour = self.detection
                obj.detection_stamp.sec, obj.detection_stamp.nanosec = divmod(int(round(det_t * 1e9)), 1_000_000_000)
                obj.detection_contour_px = contour
            else:
                obj.detection_stamp = info.header.stamp
        self.emulate_oih(t, info.header, obj, held, p)
        self.pending = (raw, obj)

    def emulate_oih(self, t, header, obj, held, palm):
        """8/12/2026 (GRASP_SIM_OBJECT_IN_HAND=1, the KUKA-like brain in the twin): the outputs of object_in_hand.
          D455 part, every main camera frame: /handover/d455_object (the object while held, found with probability OIH_D455_FOUND)
          and /handover/d455_hold (1 held, 2 empty hand).
          D405, at each detection of detect() (the real detector's measured errors with GRASP_SIM_REAL_MASK): /handover/d405_hold
          (1 held, 2 empty hand in view, 0 nothing), /handover/d405_object (the object's centre + OIH_D405_NOISE_M), /handover/d405_hand
          (the palm, when it is inside the D405 image)."""
        found455 = bool(held) and self.rng.uniform() < OIH_D455_FOUND
        if found455:
            if OIH_D455_NOISE_M > 0.0:   # 13/12: the D455 centroid's error (its own random stream: the other draws unchanged)
                self._d455_rng = getattr(self, '_d455_rng', None) or np.random.default_rng([self.seed, 455])
                o455 = HandObjectState()
                o455.header, o455.valid, o455.object_present = obj.header, obj.valid, obj.object_present
                o455.object_confidence, o455.dimensions = obj.object_confidence, obj.dimensions
                c = self._d455_rng.normal(0.0, OIH_D455_NOISE_M, 3)
                o455.object_centroid_3d = Point(x=obj.object_centroid_3d.x + float(c[0]), y=obj.object_centroid_3d.y + float(c[1]),
                                                z=obj.object_centroid_3d.z + float(c[2]))
                self.oih_d455.publish(o455)
            else:
                self.oih_d455.publish(obj)
        self.oih_pub['d455_hold'].publish(self._Int8(data=1 if found455 else 2))
        if self.detect_t == self._oih_det_t:
            return   # no new D405 frame this time
        self._oih_det_t = self.detect_t
        in_view = self.in_d405(palm)
        if os.environ.get('GRASP_SIM_NO_D405') == '1':
            return   # 21/12: the FR3 without its hand and D405 (scripts/d455_grasp_finto.py stands in for the D405's nodes)
        det = self.detection is not None and held
        self.oih_pub['d405_hold'].publish(self._Int8(data=1 if det else 2 if in_view else 0))
        if det:
            o = self.pose('grasp_sim_object')
            if o is not None:
                c = o[0] + self.rng.normal(0.0, OIH_D405_NOISE_M, 3)
                m = self._PS(); m.header = header; m.header.frame_id = 'base'
                m.point = Point(x=float(c[0]), y=float(c[1]), z=float(c[2]))
                self.oih_pt['d405_object'].publish(m)
        if in_view:
            m = self._PS(); m.header = header; m.header.frame_id = 'base'
            m.point = Point(x=float(palm[0]), y=float(palm[1]), z=float(palm[2]))
            self.oih_pt['d405_hand'].publish(m)

    def in_d405(self, p):
        """The point inside the D405 image (its pose from fr3_link8 and the camera's mounting), within its depth range."""
        l8 = self.pose('fr3_link8')
        if l8 is None:
            return False
        cam = scene.CAMERAS['d405']
        Rm, tm = cam['pose']
        Rc, tc = l8[1] @ Rm, l8[0] + l8[1] @ tm
        C = (np.asarray(p, float) - tc) @ Rc
        if not (cam['depth_range'][0] <= C[2] <= cam['depth_range'][1]):
            return False
        w, h = cam['size']
        u, v = cam['f'] * C[0] / C[2] + w / 2.0, cam['f'] * C[1] / C[2] + h / 2.0
        return 0 <= u < w and 0 <= v < h

    def detect(self, t):
        """Hands23 on the D405 every detect_s, on the frame detect_lag_s old: the outline of the visible object."""
        if t - self.detect_t < self.detect_s:
            return
        self.detect_t = t
        frame = min(self.masks, key=lambda m: abs(m[0] - (t - self.detect_lag_s)), default=None)
        self.detection = None
        if frame is None or abs(frame[0] - (t - self.detect_lag_s)) > 0.05 or np.count_nonzero(frame[1]) < MIN_PX:
            # 10/12/2026 (p35_s1_1 on the laptop: 6 trials with 0 D405 detections and 0 misses, the twin at RTF 0.6): why
            if self.trial is not None:
                why = ('no mask' if frame is None else 'mask %+.2f s off' % (frame[0] - (t - self.detect_lag_s))
                       if abs(frame[0] - (t - self.detect_lag_s)) > 0.05 else 'object < MIN_PX')
                k = why if not why.startswith('mask') else ('mask late' if frame[0] < t - self.detect_lag_s else 'mask ahead')
                w = self.trial.setdefault('d405_why', {})
                w[k] = w.get(k, 0) + 1
                if k.startswith('mask'):
                    self.trial['d405_mask_off_s'] = round(float(frame[0] - (t - self.detect_lag_s)), 3)
            return
        if REAL_MASK:   # 7/12: the real detector's measured errors on the perfect rendered mask
            m = real_mask_2d(frame[1], self.rng)
            if m is None or np.count_nonzero(m) < MIN_PX:
                if self.trial is not None:
                    self.trial['d405_missed'] = self.trial.get('d405_missed', 0) + 1
                return
            frame = (frame[0], m)
        contours, _ = cv2.findContours(frame[1], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # every piece of the object (4/11: split by the fingers, e.g. hammer head and handle), separated by (-1, -1);
        # pieces under 15 % of the largest are noise. The pose node reads both formats (handover_grasp.outline_polys)
        big = max(cv2.contourArea(k) for k in contours)
        pieces = [cv2.approxPolyDP(k, 1.5, True).reshape(-1) for k in contours if cv2.contourArea(k) >= 0.15 * big]
        if PRESERVE_HOLES:
            from franka_experiments.utils.grasp_masks import contours_with_holes
            pieces = [p.reshape(-1) for p in contours_with_holes(frame[1])]
        c = np.concatenate([np.r_[p, -1, -1] for p in pieces])[:-2] if MULTI_PIECE or PRESERVE_HOLES else \
            cv2.approxPolyDP(max(contours, key=cv2.contourArea), 1.5, True).reshape(-1)
        if len(c) >= 6:
            self.detection = (frame[0], [int(v) for v in c])
            if self.trial is not None:
                self.trial['d405_detections'] += 1

    def pose(self, frame):
        try:
            tf = self.tf.lookup_transform('base', frame, Time()).transform
        except TransformException:
            return None
        q, p = tf.rotation, tf.translation
        return np.array([p.x, p.y, p.z]), scene.quat_matrix((q.w, q.x, q.y, q.z))

    # ------------------------------------------------------------ user
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def posture(self):
        return scene.hand_posture(self.trial['object']) if self.trial else 'cup'

    def _say_grasp(self):
        """GRASP_SIM_CMD_EACH_OFFER: the operator's 'grasp' command for the new offer (see __init__)."""
        if self.cmd_pub is not None:
            self.cmd_pub.publish(String(data='grasp'))
            self._last_cmd_t = self.now()

    def set_state(self, state):
        self.state, self.state_t = state, self.now()

    def move(self, target, duration):
        t, (p, R) = self.now(), self.hand
        self.motion = (t, duration, p.copy(), np.asarray(target, float), R)

    def new_trial(self):
        name = self.plan[len(self.results)]
        rng = np.random.default_rng([self.seed, len(self.results)])  # the same poses in every run of a seed: paired comparisons
        key = len(self.results)
        # 11/12 (GRASP_SIM_TRIAL_KEY=1): the trial's scenario and all its noise from (seed, object, repetition) only, not from the
        # trials before it: a change that alters one trial no longer reshuffles the later ones, and a run with only some objects
        # makes the same trials as the full run (screens on the objects of interest, paired with the full baseline)
        rep_ = sum(1 for r in self.results if r.get('object') == name)
        key = 1000 * (zlib.crc32(name.encode()) % 100000) + rep_
        rng = np.random.default_rng([self.seed, key])
        self.rng = np.random.default_rng([self.seed, key, 5])
        o = scene.OBJECTS[name]
        # the user's own offers (bag skeletons): the wrist 0.36 m ahead of and 0.20 m below the shoulder: standing at the table's edge,
        # the palm at y -0.27 .. -0.15 and 0.40-0.52 m over the table (elbow height)
        gy, gz = (-0.27, -0.15), (0.40, 0.52)
        palm = np.array([rng.uniform(0.45, 0.60), rng.uniform(*gy), rng.uniform(*gz)])
        yaw, tilt = rng.uniform(-15.0, 15.0), rng.uniform(-10.0, 10.0)
        offer, bag_pose = None, None
        if True:
            # 2/12 (the user: "you show the back of the hand"): with the person, the hand is decided HERE with its orientation (the world
            # no longer swaps it): the object's own way, the hands alternating from one trial to the next
            plan = (scene.MODE_OF.get(scene.hand_posture(name).replace('_l', ''), 'palm'), 'l' if key % 2 else 'r')
            # 12/12 (the user): GRASP_SIM_MODE_FOR="watch:end,bottle:end" this object's way instead of its posture's (the watch fell back to
            # the old capsule hand's impossible placement; the bottle with a part sticking out)
            mf = dict(x.split(':', 1) for x in os.environ.get('GRASP_SIM_MODE_FOR', '').split(',') if ':' in x)
            if name in mf:   # 'a/b/c': in turn, by round and seed (every way gets tried)
                ch = mf[name].split('/')
                rnd = sum(1 for r_ in self.results if r_.get('object') == name)
                plan = (ch[(rnd + (self.seed if hasattr(self, 'seed') else 0)) % len(ch)], plan[1])
            scene.OFFER.pop(name, None)
        if plan is not None:   # 2/12: this trial's way of offering (scene.OFFER, also sent to the world)
            mode, side = plan
            offer = scene.offer_set(name, mode, side, rng)
            if offer is not None:
                o = dict(o, palm=offer['palm'])
                op = scene.offer_pose_person(mode, side, rng, name)
                if op is not None:   # 2/12: the user's own offer from the bags, the person facing the robot
                    offer = dict(offer, stand=op['stand'], facing=op['facing'])
                    bag_pose = (op['palm'], op['R'])
                msg_ = String(data=json.dumps(dict(offer, object=name)))
                # 7/12/2026 (FR3 twin, 'joint 6' reflexes at +3.9..+4.4 rad/s 0.1 s after OFFER): the world switched the person to
                # the next trial's hand at once, while the FR3 was still at the previous hand-over (OPEN): the new arm was placed
                # through links 6/7 (contacts of 6-16 kN), the wrist thrown, the reflex. A real person does not. GRASP_SIM_OFFER_AT_TAKE=1:
                # the new offer goes to the world only when the hand takes the object (state TAKE: the executor is back HOME)
                self._pending_offer = msg_
        if name in getattr(scene, 'LAB_OFFERS', {}):   # 22/12: the user's own offer of this object, as in the lab
            lo = scene.LAB_OFFERS[name]
            lo = dict(lo[sum(1 for r_ in self.results if r_.get('object') == name) % len(lo)])
            if scene.NATURAL:
                lo = scene.natural_lab(name, lo, rng)
            bag_pose = (lo.pop('give'), lo.pop('Rh'))
            offer = lo
            scene.OFFER[name] = {k: v for k, v in lo.items() if k != 'label'}
            o = dict(o, palm=lo['palm'])
            self._pending_offer = String(data=json.dumps(dict(offer, object=name)))
        # the hand as the person offers it (scene.hand_rotation_person), the hand of the offer when one is given
        R = scene.hand_rotation_person(o['palm'], palm, (offer or {}).get('side', 'r'), yaw, tilt)
        if bag_pose is not None:
            palm, R = np.asarray(bag_pose[0], float).copy(), np.asarray(bag_pose[1], float)
        away = np.r_[np.asarray(scene.PERSON_XY) - palm[:2], 0.0]
        far = palm + 0.40 * away / np.linalg.norm(away) - [0.0, 0.0, 0.05]
        if offer is not None and 'stand' in offer:
            # 2/12, 13:40: with the standing person the hand rests where a relaxed person holds the object before and after giving it:
            # in front of the waist on the offering side (32 cm ahead, 17 cm out, at the elbow's height); 40 cm towards PERSON_XY fell inside the
            # chest of the person now standing at the table (a long object then went into the torso and the hand was pushed out in a jump)
            st, fc = np.asarray(offer['stand'], float), np.r_[np.asarray(offer['facing'], float), 0.0]
            lat = np.cross([0.0, 0.0, 1.0], fc) * (1.0 if offer.get('side', 'r') == 'l' else -1.0)
            far = np.r_[st, scene.FLOOR_Z] + 0.32 * fc + 0.17 * lat + np.array([0.0, 0.0, 1.2])   # the forearm level, the elbow ~90 deg
        self.trial = {'n': len(self.results) + 1, 'object': name, 'key': key, 'palm': o['palm'], 'give': palm.round(3).tolist(),
                      'offer': (offer or {}).get('mode', 'natural'), 'hand_side': (offer or {}).get('side', 'r'),
                      'yaw_deg': round(yaw, 1), 'tilt_deg': round(tilt, 1), 'pose': 'default', 'grasps': 0, 'd405_detections': 0, 'reoffers': 0,
                      'aborts': [], 'phases': [], 'returns': 0, 'tcp_path_m': 0.0, 'tcp_rot_deg': 0.0,
                      'clearance_cm': None, 't0': self.now(), 'far': far, 'R': R}
        if self.hand is None:
            self.hand = (far, R)
        side_now = (offer or {}).get('side')
        if offer is not None and 'stand' in offer and side_now and getattr(self, 'last_side', side_now) != side_now:
            # 2/12, 13:00 (the user's screenshot 12:52:44: the new hand reached across the belly to the other hand's rest point): the
            # other hand offers: it starts hanging at its own side and rises to its rest point (the first hand drops)
            st, fc = np.asarray(offer['stand'], float), np.r_[np.asarray(offer['facing'], float), 0.0]
            lat = np.cross([0.0, 0.0, 1.0], fc) * (1.0 if side_now == 'l' else -1.0)
            self.hand = (np.r_[st, scene.FLOOR_Z] + 0.08 * fc + 0.20 * lat + np.array([0.0, 0.0, 0.85]), R)
        self.last_side = side_now or getattr(self, 'last_side', None)
        self.motion = (self.now(), COME_S, self.hand[0].copy(), far, R)  # away, already turned for the next object
        self.get_logger().info(f'trial {self.trial["n"]}/{len(self.plan)}: {name}, {self.trial["offer"]} ({self.trial["hand_side"]} hand), palm {o["palm"]}, '
                               f'hand-over at {palm.round(2).tolist()}')

    def tick(self):
        t = self.now()
        if t <= 0.0:
            return
        if self.state == 'WAIT':
            if getattr(self, 'home_tcp', None) is None:   # 10/12: the brain's HOME pose = the TCP at rest before the first trial
                p = self.pose('fr3_hand_tcp')
                if p is not None:
                    self.home_tcp = np.asarray(p[0], float).copy()
            if len(self.ready) == len(READY):
                # 2/12: no warm-up offer (the standing person cannot reach under the D405 at the start pose): the first trial warms the
                # grasp node up
                self.get_logger().info('pipeline ready, no warm-up (standing person)')
                self.new_trial()
                if CMD_STILL and self.cmd_pub is not None:
                    self.cmd_pub.publish(String(data='home'))   # the brain starts enabled: it waits for the first 'grasp' too
                self.hand, self.counted = (self.trial['far'], self.trial['R']), self.trial['object']
                self.set_state('AWAY')
            elif time.monotonic() - self.wait_logged > 10.0:
                self.wait_logged = time.monotonic()
                self.get_logger().info(f'waiting for: {", ".join(k for k in READY if k not in self.ready)}')
            return

        tr, elapsed = self.trial, t - self.state_t
        if self.state == 'FINAL_AWAY' and elapsed >= COME_S + 0.1:
            self.write_result()
            self.summary()
            raise SystemExit
        stuck = self.state == 'AWAY' and elapsed > STUCK_S and self.phase != 'HOME'
        if stuck and not tr.get('stuck'):  # the next object goes ahead: its grasps replace the stale one
            self.get_logger().error(f'executor still in {self.phase} {STUCK_S:.0f} s after the trial: next trial anyway')
            tr['stuck'] = self.phase
            self.arm_home_pub.publish(Empty())  # 10/11: arm jammed, put back at the start pose (trial marked 'stuck')
        if (self.state == 'AWAY' and elapsed >= AWAY_S and t - self.motion[0] >= self.motion[1]
                and (self.phase == 'HOME' or stuck) and (self.arm_at_home(elapsed) or stuck)):
            if AUDIT_WITHDRAWAL and self.results:
                self.write_result()
            self.held = tr['object']
            if getattr(self, '_pending_offer', None) is not None:   # GRASP_SIM_OFFER_AT_TAKE: now the person switches hands
                self.offer_pub.publish(self._pending_offer)
                self._pending_offer = None
                if not CMD_STILL:
                    self._say_grasp()
            self.set_state('TAKE')
        elif self.state == 'TAKE' and elapsed >= TAKE_S:
            self.move(np.array(tr['give']), COME_S)
            tr.setdefault('arrive_t', t + COME_S)
            self.set_state('COME')
        elif self.state == 'COME' and elapsed >= COME_S:
            tr.setdefault('give_t', t)
            self.set_state('GIVE')
        elif self.state == 'BACK' and elapsed >= BACK_S:
            self.move(np.array(tr['give']), BACK_S)  # ~0.5 m/s: the observer's approach is >= 0.3 m/s
            self.set_state('COME')
        elif self.state == 'GIVE':
            # 10/12/2026: the brain waits for a new command after the gripper is re-armed (lab: the operator says "Franka, grasp" once it
            # is armed). The person's 'grasp' at the offer came 1-3 s BEFORE the re-arm of the previous grasp and was lost: half the
            # offers ended "no grasp in 25 s" (vis10, 9/12 val9b). With the robot at HOME in front of the offer, the person says it
            # again every CMD_REPEAT_S, as the operator does
            if CMD_STILL and tr.get('cmd_t') is None and self.state_t + CMD_STILL[tr['key'] % len(CMD_STILL)] <= t:
                tr['cmd_t'] = round(t, 3)
                self._say_grasp()
            if (self.cmd_pub is not None and self.phase == 'HOME' and t - getattr(self, '_last_cmd_t', -1e9) >= CMD_REPEAT_S
                    and (not CMD_STILL or tr.get('cmd_t') is not None)):
                self._say_grasp()
            # 11/12 (the bottle offered 98 cm from the base, 'too far', offered again at the same place 3 times): after the robot's 'no'
            # (SHAKE: out of reach) the person comes 15 cm nearer the robot, once, as one does
            if self.phase == 'SHAKE' and not tr.get('came_nearer'):
                tr['came_nearer'] = True
                g_ = np.asarray(tr['give'], float)
                tr['give'] = list(g_ - 0.15 * np.r_[g_[:2], 0.0] / max(float(np.linalg.norm(g_[:2])), 1e-6))
                self.move(np.array(tr['give']), 1.0)
                self.get_logger().info(f'trial {tr["n"]}: the robot said too far: the person comes 15 cm nearer')
            if self.phase == 'HOME' and t - max(self.phase_t, self.state_t) >= REOFFER_S:
                back = np.asarray(tr['far']) - tr['give']
                self.move(tr['give'] + BACK_M * back / np.linalg.norm(back), BACK_S)
                tr['reoffers'] += 1
                self.set_state('BACK')
            elif (self.phase == 'HOLD' or (self.phase == 'CLOSE' and RELEASE_ON_CLOSE_S > 0.0 and t - self.phase_t >= RELEASE_ON_CLOSE_S)) \
                    and not ((float(self.fingers.sum()) < HOLD_IF_EMPTY_M and not self.pinched()) or self._fingers_moving(t)):
                # 12/12 (twin RQ: after a closing on nothing the person had already let go, the retry found no object): GRASP_SIM_HOLD_IF_EMPTY=1
                # the person lets go only when the gripper holds something (fingers stopped wider than HOLD_IF_EMPTY_M); closed on
                # nothing she keeps offering it, as a person who feels no pull
                # 10/12/2026 (the user: "held by the handle, it has to rip it out of my hand: close, then give me the time to take the
                # fingers off the handle"): the person lets go once the gripper has been closing RELEASE_ON_CLOSE_S, before the lift
                tcp, obj = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
                tr['letgo'] = None if tcp is None or obj is None else tcp[1].T @ (obj[0] - tcp[0])
                self.held = ''
                self.set_state('LETGO')
            elif t - tr['give_t'] > GIVE_TIMEOUT_S:
                self.finish(False, 'no grasp in %.0f s' % GIVE_TIMEOUT_S)
        elif self.state == 'LETGO':
            # an object resting on an open palm: the hand first goes down, away from the object and the fingers above it,
            # then to its far pose. Straight to 'far' the palm swept the gripper's fingers, 1-2 cm over it in a top-down grasp
            # (sim 31/10: 111-173 N between the hand and the fingers in HOLD, the mouse knocked out)
            open_palm = scene.hand_posture(tr['object']) in ('cup', 'flat')
            # 10/12/2026 (v15 bags: cube / box / bottle held at 46-48 mm, then squeezed out of the gripper before the lift: the person
            # let go during the closing and 0.3 s later took the hand away; its kinematic finger capsules swept through the object): a
            # person keeps the hand where it is until the robot has lifted the object off it; the hand moves only from the lift on
            if self.phase not in ('HOLD', 'RETURN', 'HOME', 'OPEN', 'RETREAT') and not tr.get('lifted'):
                pass
            elif not tr.get('lifted'):
                tr['lifted'], self.state_t = True, t   # the let-go's own timing from the lift
            elif open_palm and 'drop' not in tr and elapsed >= LETGO_S:
                tr['drop'] = self.hand[0] - DROP_M * self.hand[1][:, 2]
                self.move(tr['drop'], DROP_S)
            elif (elapsed >= LETGO_S + (DROP_S if open_palm else 0.0) and self.motion[3] is not tr['far']):
                self.move(tr['far'], COME_S)
            # 10/12/2026 (tazza11b: 'dropped' with the cup held all the way, bag): the person now lets go during the closing
            # (RELEASE_ON_CLOSE_S) and the fingers then centre the object by 3-4 cm: the slip's reference is taken again when the lift
            # starts (the gripper closed), not at the let-go
            if self.phase == 'HOLD' and not tr.get('letgo_at_lift'):
                tcp_, obj_ = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
                if tcp_ is not None and obj_ is not None:
                    tr['letgo'], tr['letgo_at_lift'] = tcp_[1].T @ (obj_[0] - tcp_[0]), True
            if self.phase in ('OPEN', 'RETREAT', 'RETURN', 'HOME'):
                tcp, obj = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
                if 'width_mm' not in tr:
                    # Only HOLD supplies the width at lift. An aborted close has no such measurement.
                    self.finish(False, 'grasp not confirmed before lift')
                elif tr.get('letgo') is None or tcp is None or obj is None:
                    self.finish(False, 'no TF')
                else:
                    slip = float(np.linalg.norm(tcp[1].T @ (obj[0] - tcp[0]) - tr['letgo']))
                    tr['slip_cm'] = round(100 * slip, 1)
                    empty = tr['width_mm'] < 1000 * EMPTY_WIDTH_M and not (CONTACT_HELD and tr.get('pinch_n', 0.0) >= PINCH_HELD_N)
                    if R2H and slip < SLIP_M and not empty:
                        self.r2h_start(t)
                    else:
                        self.finish(slip < SLIP_M and not empty,
                                    'gripper closed empty' if empty else 'dropped' if slip >= SLIP_M else '')
        elif self.state == 'R2H':
            self.r2h_tick(t, elapsed)

        if self.state in ('GIVE', 'LETGO') and self.phase in NEAR:
            self.clearance()
        tcp = self.pose('fr3_hand_tcp') if tr is not None and self.phase in ('PREGRASP', 'APPROACH') else None
        if tcp is not None and self.tcp_last is not None:
            tr['tcp_path_m'] = round(tr['tcp_path_m'] + float(np.linalg.norm(tcp[0] - self.tcp_last[0])), 3)
            cos = (np.trace(self.tcp_last[1].T @ tcp[1]) - 1.0) / 2.0
            tr['tcp_rot_deg'] = round(tr['tcp_rot_deg'] + float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0)))), 1)
        self.tcp_last = tcp

        # hand pose: motion, sway while giving
        if self.motion is not None:
            t0, T, p0, p1, R = self.motion
            p = min_jerk(p0, p1, (t - t0) / T)
            if self.state == 'GIVE':
                p = p + self.sway_at(t)
            self.hand = (p, R)
        if self.hand is not None:
            p, R = self.hand
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base'
            msg.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            q = scene.matrix_quat(R)
            msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(
                float, q)
            self.hand_pub.publish(msg)
            ha = self.hand_actual
            if ha is not None and t - ha[0] < 0.1:   # the physical hand of the world, when it reports it
                self.history.append((t, ha[1].copy(), ha[2], self.held))  # perceived
            else:
                self.history.append((t, self.hand[0].copy(), R, self.held))  # perceived
        self.held_pub.publish(String(data=self.held))
        self.gripper_pub.publish(Bool(data=self.close))

    def clearance(self):
        """Finger pads (boxes ~1 cm thick, 5.5 cm long) - hand bones and palm, surface to surface."""
        tr, (p, R) = self.trial, self.hand
        ha, lp, t = self.hand_actual, self.live_pts, self.now()
        bones = self.bones[self.posture()]
        if ha is not None and lp is not None and t - ha[0] < 0.1 and abs(lp[0] - t) < 0.1:
            # 2/12: the visible hand where it is, its bones from its own 21 points (the skin's radius ~1.1 cm, the palm 1.2 cm)
            p, R = ha[1], ha[2]
            P = lp[1]
            bones = [(P[a], P[b], 0.011) for a, b in scene.BONES] + [(P[0], P[9], 0.012), (P[5], P[17], 0.012)]
        fingers = [self.pose(f) for f in ('fr3_leftfinger', 'fr3_rightfinger')]
        if any(f is None for f in fingers):
            return
        pads = [(f[0] + f[1] @ [0.0, 0.0095, 0.005], f[0] + f[1] @ [0.0, 0.0095, 0.05]) for f in fingers]
        d = pad_clearance(pads, bones, p, R)
        tr['clearance_cm'] = round(100 * d, 1) if tr['clearance_cm'] is None else min(tr['clearance_cm'], round(100 * d, 1))
        if self.state == 'GIVE':   # 22/12: clearance_cm goes on while the person opens the hand; this one stops before the let-go
            tr['clear_take_cm'] = min(tr.get('clear_take_cm', 99.0), round(100 * d, 1))

    def on_reflex(self, msg):
        """The FR3 firmware's joint_velocity_violation (mujoco_world, GRASP_SIM_FR3_LIMITS=1): the real robot stops, the hand-over fails."""
        if self.trial is not None and self.state in ('GIVE', 'LETGO', 'COME'):
            self.trial['reflex'] = msg.data
            self.get_logger().warn(f'trial {self.trial["n"]}: FR3 reflex ({msg.data}): the robot stopped')
            self.finish(False, f'FR3 reflex: {msg.data}')
            self.arm_home_pub.publish(Empty())   # the error recovery: the arm back at the start pose for the next trial (clears the reflex)

    def on_world_offer(self, msg):
        o = json.loads(msg.data)
        if o.get('src') != 'world':
            return
        name = o.pop('object')
        scene.OFFER[name] = o

    def pinched(self):
        return CONTACT_HELD and float(getattr(self, 'pinch_n', 0.0)) >= PINCH_HELD_N

    def on_hand_force(self, msg):
        if len(msg.data) > 4:
            self.pinch_n = float(msg.data[4])
        tr = getattr(self, 'trial', None)
        # AWAY already has the next trial's scenario. Charge the measured
        # withdrawal to the preceding offer, even after an unsuccessful close.
        if AUDIT_WITHDRAWAL and self.state in ('AWAY', 'FINAL_AWAY') and self.results:
            tr = self.results[-1]
            if len(msg.data) >= 2:
                tr['withdrawal_force_t'] = float(msg.data[1])
        if tr is not None and msg.data:
            # Preserve even sub-centinewton contacts. Round only for display.
            tr['hand_force_max_n'] = max(tr.get('hand_force_max_n', 0.0), float(msg.data[0]))
            k = 'hand_force_release_n' if self.state in ('LETGO', 'AWAY', 'FINAL_AWAY') or self.close else 'hand_force_take_n'   # 11/12: the rigid fingers opening against the closed gripper
            tr[k] = max(tr.get(k, 0.0), float(msg.data[0]))
            if len(msg.data) > 3 and self.state in ('COME', 'GIVE', 'LETGO'):   # 11/12: the robot pushing the held object, gripper open (COME: a push on the way to the standoff was missed)
                tr['bump_n'] = round(max(tr.get('bump_n', 0.0), float(msg.data[2])), 1)
                tr['push_cm'] = round(max(tr.get('push_cm', 0.0), 100.0 * float(msg.data[3])), 1)

    def write_result(self):
        row = self.results[-1]
        if AUDIT_WITHDRAWAL:
            # The world publishes one peak per 10 ms of simulated time.
            row['withdrawal_verified'] = row.get('withdrawal_force_t', -1.) >= self.now() - 0.05
            self.get_logger().info(f"trial {row['n']} through withdrawal: hand peak {row.get('hand_force_max_n')} N")
        with open(os.path.join(self.out_dir, 'trials.jsonl'), 'a', encoding='utf-8') as file:
            file.write(json.dumps(row) + '\n')

    def finish(self, success, why):
        tr = self.trial
        tr.update(success=bool(success), outcome='ok' if success else why)
        if not success and tr['aborts']:
            tr['outcome'] += ' (aborts: ' + '; '.join(dict.fromkeys(tr['aborts'])) + ')'
        self.get_logger().info(f'trial {tr["n"]} {tr["object"]}: {"SUCCESS" if success else "FAIL " + tr["outcome"]}'
                               f', CLOSE after {tr.get("close_s")} s, clearance {tr["clearance_cm"]} cm, hand force {tr.get("hand_force_max_n", "-")} N, '
                               f'object bumped {tr.get("bump_n", 0.0)} N / {tr.get("push_cm", 0.0)} cm, '
                               f'grasps {tr["grasps"]}')
        row = {k: v for k, v in tr.items() if k not in ('far', 'R', 't0', 'give_t', 'arrive_t', 'letgo', 'place', 'drop')}
        row['sim_t0'], row['sim_t1'] = round(float(tr['t0']), 3), round(float(self.now()), 3)   # 11/12: to cut the trial from GRASP_SIM_VIDEO
        self.results.append(row)
        if not AUDIT_WITHDRAWAL:
            self.write_result()
        self.held = ''
        if len(self.results) == len(self.plan):
            self.move(tr['far'], COME_S)
            if AUDIT_WITHDRAWAL:
                if self.cmd_pub is not None and FORCE_HOME_S > 0.0:
                    self.cmd_pub.publish(String(data='home'))
                self.set_state('FINAL_AWAY')
                return
            self.summary()
            raise SystemExit
        # 10/12/2026 (the user: "after each grasp back to the initial pose", "put it back home by force"): the operator's 'home' (the
        # brain stops following and returns; the next offer's 'grasp' starts it again), then arm_at_home puts the arm at the start pose
        if self.cmd_pub is not None and FORCE_HOME_S > 0.0:
            self.cmd_pub.publish(String(data='home'))
        self.new_trial()
        self.counted = self.trial['object']
        self.set_state('AWAY')
        self.park_pub.publish(Empty())  # the person picks up what fell

    # ------------------------------------------------------------ robot-to-human (GRASP_SIM_R2H)
    def r2h_start(self, t):
        """The grasp held: the person's empty hand, palm up, goes back out where the object was offered (take or no-take)."""
        tr = self.trial
        palm = np.asarray(tr['give'], float) + np.array([0.0, 0.0, -0.03])
        R = scene.hand_rotation_person('UP', palm, tr.get('hand_side', 'r'), 0.0, 0.0)
        to_body = -np.r_[palm[:2] - np.asarray(scene.PERSON_XY), 0.0]
        to_body = np.r_[0.0, -1.0, 0.0] if np.linalg.norm(to_body) < 1e-6 else to_body / np.linalg.norm(to_body)
        # the no-take hand-overs only at the end of the run (the object stays in the gripper: no clean next trial after them)
        notake = len(self.results) >= len(self.plan) - R2H_NOTAKE_N
        self.rr = dict(mode='notake' if notake else 'take', t0=t, palm=palm, R=R, out=False, present_t=None,
                       grab_t=None, open_t=None, tcp0=None, peak=0.0, yield_m=0.0, pull=palm + R2H_PULL_M * to_body + [0.0, 0.0, 0.02],
                       withdraw_t=None)
        tr['r2h_mode'] = self.rr['mode']
        self.held = ''
        self.get_logger().info(f'trial {tr["n"]}: R2H, the empty hand held out ({self.rr["mode"]})')
        self.set_state('R2H')

    def r2h_tick(self, t, elapsed):
        rr, tr = self.rr, self.trial
        if not rr['out'] and elapsed >= 1.0:   # the hand back out, palm up, after the lift
            rr['out'] = True
            self.move(rr['palm'], COME_S)
            self.motion = (self.motion[0], self.motion[1], self.motion[2], self.motion[3], rr['R'])
        tcp, obj = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
        if rr['present_t'] is not None and rr['open_t'] is None:   # the force the receiver feels until the robot opens
            rr['peak'] = max(rr['peak'], getattr(self, 'f_ext', 0.0) - rr.setdefault('f0', getattr(self, 'f_ext', 0.0)))
        # 13/12 night: only while the robot still holds it (R2B: the reach cleared by the RELEASED after an open on the palm's touch
        # scored those hand-overs 'released without a take')
        if self.phase != 'PRESENT' and rr.get('reach_t') is not None and rr['grab_t'] is None and rr['open_t'] is None:
            rr['reach_t'] = None
            self.move(rr['palm'], 0.6)                                             # back under, waiting for the next presentation
            self.motion = (self.motion[0], self.motion[1], self.motion[2], self.motion[3], rr['R'])
        if self.phase == 'PRESENT' and rr['present_t'] is None:
            rr['present_t'] = t
            tr['r2h_present_s'] = round(t - rr['t0'], 2)
        opened = not self.close
        if rr['grab_t'] is None and opened and rr['present_t'] is not None and rr['open_t'] is None:
            rr['open_t'] = t                                                      # the robot let go with nobody holding it
        if rr['present_t'] is not None and rr['grab_t'] is None and t - getattr(self, '_r2h_dbg_t', -1e9) > 1.0:
            self._r2h_dbg_t = t
            self.get_logger().info(f"R2H wait: mode {rr['mode']}, object {None if obj is None else np.round(obj[0], 3).tolist()}, hand "
                                   f"{np.round(self.hand[0], 3).tolist()}, gripper {'closed' if self.close else 'open'}, phase {self.phase}")
        # 13/12 (R2A5: the watch taken while the robot was going back, pulled out of the gripper at 73 N): the receiver reaches for
        # the object only while the robot presents it: after R2H_REACT_S the hand goes up to it (0.4 s), then takes it
        if (rr['mode'] == 'take' and rr['grab_t'] is None and rr['open_t'] is None and self.phase == 'PRESENT'
                and rr['present_t'] is not None and obj is not None and rr.get('reach_t') is None and t - self.phase_t >= R2H_REACT_S):
            rr['reach_t'] = t
            # 13/12 night (R2C6 t3: the palm sent 3.5 cm under the CENTRE of a tall object went into it at 22-55 N): the palm 1 cm under
            # the object's lowest point along the palm's normal (its extent from scene.OBJECTS dimensions and its pose)
            n_ = rr['R'][:, 2]
            dims = np.asarray(scene.OBJECTS.get(tr['object'], {}).get('dimensions', (0.07, 0.07, 0.07)), float)
            half = 0.5 * float(np.abs(np.asarray(obj[1], float).T @ n_) @ dims)
            rr['near_m'] = max(0.10, half + 0.02)                                  # the palm at the object's bottom: grab it
            self.move(np.asarray(obj[0], float) - (half + 0.01) * n_, 0.4)   # the palm just under the object
            self.motion = (self.motion[0], self.motion[1], self.motion[2], self.motion[3], rr['R'])
        if (rr['mode'] == 'take' and rr.get('reach_t') is not None and rr['grab_t'] is None and not rr.get('stopped')
                and getattr(self, 'f_ext', 0.0) - rr.get('f0', getattr(self, 'f_ext', 0.0)) > R2H_TOUCH_N):
            rr['stopped'] = True                                                   # the reach stops where the hand touched
            self.move(self.hand[0], 0.05)
            self.motion = (self.motion[0], self.motion[1], self.motion[2], self.motion[3], rr['R'])
            self.get_logger().info(f'R2H: the reaching hand touched ({getattr(self, "f_ext", 0.0):.0f} N on the robot): stops there')
        if (rr['mode'] == 'take' and rr['grab_t'] is None and rr['open_t'] is None and self.phase == 'PRESENT'
                and rr.get('reach_t') is not None and t - rr['reach_t'] >= 0.45 and obj is not None
                and float(np.linalg.norm(obj[0] - self.hand[0])) < rr.get('near_m', 0.10)):
            rr['grab_t'], rr['tcp0'] = t, None if tcp is None else tcp[0].copy()
            rr['grab_d'] = float(np.linalg.norm(obj[0] - self.hand[0]))           # the object's distance from the hand when taken
            self.r2h_pub.publish(Bool(data=True))
            self.move(self.hand[0] + (rr['pull'] - rr['palm']), R2H_PULL_S)   # the pull from where the hand took it
            self.motion = (self.motion[0], self.motion[1], self.motion[2], self.motion[3], rr['R'])
        if rr['grab_t'] is not None and rr['open_t'] is None:
            if tcp is not None and rr['tcp0'] is not None:
                rr['yield_m'] = max(rr['yield_m'], float(np.linalg.norm(tcp[0] - rr['tcp0'])))
            if opened:
                rr['open_t'] = t
        # 24/12: the whole way the arm goes with the hand, and the force on it, while the fingers open too (they were read up to the command only)
        if rr['grab_t'] is not None and rr['tcp0'] is not None and tcp is not None:
            rr['with_m'] = max(rr.get('with_m', 0.0), float(np.linalg.norm(tcp[0] - rr['tcp0'])))
            if R2H_TRACE:                                                      # seconds, force [N], tool, hand, object, the gripper told to open
                tr.setdefault('r2h_trace', []).append([round(float(x), 4) for x in (t - rr['grab_t'], *self.f_vec, *tcp[0], *self.hand[0],
                                                      *(obj[0] if obj is not None else [0.0] * 3), rr['open_t'] is not None)])
            if rr['open_t'] is not None and t - rr['open_t'] <= 0.6:
                rr['peak_open'] = max(rr.get('peak_open', 0.0), getattr(self, 'f_ext', 0.0) - rr.get('f0', 0.0))
        done = None
        if rr['open_t'] is not None and t - rr['open_t'] >= R2H_GIVEN_S:
            near = obj is not None and float(np.linalg.norm(obj[0] - self.hand[0])) < 0.15
            if rr.get('reach_t') is not None and rr['open_t'] >= rr['reach_t'] and (rr['grab_t'] is None or rr['open_t'] < rr['grab_t']):
                # 13/12 (R2B: released as the palm came up under the object, before the fingers closed on it): the hand was there
                near = obj is not None and float(np.linalg.norm(obj[0] - self.hand[0])) < max(0.15, rr.get('near_m', 0.0) + 0.05)
                done = 'given (on the palm)' if near else 'dropped'
            elif rr['grab_t'] is None or rr['open_t'] < rr['grab_t']:
                done = 'released without a take'
            else:
                # 14/12 night (R2F6 / R2G6 t11: a 20 cm bottle taken by its bottom, tilted in the hand, its origin 19 cm from it, held,
                # seen in the video, scored 'dropped'): taken = still up (over 0.15 m) and within 0.30 m of the hand; a dropped object
                # ends on the table or the floor (z < 0.10)
                near = (obj is not None and float(obj[0][2]) > 0.15
                        and float(np.linalg.norm(obj[0] - self.hand[0])) < max(0.30, rr.get('grab_d', 0.0) + 0.05))
                done = 'given' if near else 'dropped'
        elif rr['mode'] == 'notake' and rr['present_t'] is not None and t - rr['present_t'] >= 4.0 and rr['withdraw_t'] is None:
            rr['withdraw_t'] = t                                                  # the hand goes away without taking
            self.move(tr['far'], COME_S)
        elif rr['withdraw_t'] is not None and t - rr['withdraw_t'] >= 3.0:
            done = 'kept (no take)'
        elif rr['grab_t'] is not None and t - rr['grab_t'] >= 6.0:
            done = 'not released'
        elif rr['present_t'] is None and not self.close and rr['out']:
            done = 'released before presenting'                                   # the robot opened on the way to the hand
        elif rr['present_t'] is None and elapsed >= R2H_WAIT_S:
            done = 'no give (never presented)'
        if done is None:
            return
        tr.update(r2h=done, r2h_ok=done in ('given', 'given (on the palm)', 'kept (no take)'), r2h_peak_n=round(rr['peak'], 1),
                  r2h_yield_cm=round(100 * rr['yield_m'], 1),
                  r2h_with_cm=round(100 * rr.get('with_m', 0.0), 1), r2h_peak_open_n=round(rr.get('peak_open', 0.0), 1),
                  r2h_release_s=None if rr['grab_t'] is None or rr['open_t'] is None else round(rr['open_t'] - rr['grab_t'], 2))
        self.get_logger().info(f'trial {tr["n"]} R2H: {done}, take -> open {tr["r2h_release_s"]} s, peak {tr["r2h_peak_n"]} N, '
                               f'arm followed {tr["r2h_yield_cm"]} cm, object '
                               + ('-' if obj is None else f'at z {obj[0][2]:.2f} m, {100 * float(np.linalg.norm(obj[0] - self.hand[0])):.0f} cm from the hand')
                               + (f' ({100 * rr["grab_d"]:.0f} cm when taken)' if rr.get('grab_d') is not None else ''))
        self.r2h_pub.publish(Bool(data=False))
        self.finish(True, '')

    def arm_at_home(self, elapsed):
        """10/12/2026 (the user: "after each grasp back to the initial pose, not starting from where it was"; 13:15 "you may also
        put it back home by force, without waiting for it to get there"): the next offer only with the brain at HOME and the measured
        TCP within HOME_TOL_M of the start pose (recorded before the first trial), still. FORCE_HOME_S after the trial without it:
        /grasp_sim/arm_home puts the arm back at the start pose at rest (once per trial); HOME_WAIT_S at most"""
        p = self.pose('fr3_hand_tcp')
        if p is None or getattr(self, 'home_tcp', None) is None:
            return True
        prev, self._home_prev = getattr(self, '_home_prev', None), np.asarray(p[0], float).copy()
        still = prev is not None and float(np.linalg.norm(p[0] - prev)) < 0.002
        near = float(np.linalg.norm(np.asarray(p[0]) - self.home_tcp)) <= HOME_TOL_M
        ok = self.phase == 'HOME' and near and still
        tr = self.trial if self.trial is not None else {}
        # only with the arm still: stopped short of home (the brain's target already there); moving, it is still on its way and the
        # follower would take it back out to the brain's target
        # at once once the brain is at HOME (its target home: nothing takes the arm back out); in RETURN after FORCE_HOME_S, still
        if (not ok and FORCE_HOME_S > 0.0 and not near and not tr.get('forced_home')
                and ((self.phase == 'HOME') or (self.phase == 'RETURN' and elapsed > FORCE_HOME_S and still))):
            tr['forced_home'] = True
            self.get_logger().info(f'arm not home {FORCE_HOME_S:.0f} s after the trial ({100 * float(np.linalg.norm(np.asarray(p[0]) - self.home_tcp)):.0f} cm): put back at the start pose')
            self.arm_home_pub.publish(Empty())
        if not ok and elapsed > HOME_WAIT_S:
            self.get_logger().warn(f'arm not back home {HOME_WAIT_S:.0f} s after the trial: next offer anyway', throttle_duration_sec=5.0)
            return True
        return ok

    def summary(self, note=''):
        lines = ['object        trials  success  CLOSE after [s]  aborts  min clearance [cm]  touched  '
                 'arm / wrist travel [rad]  max joint change [rad]', '-' * 132]
        for name in dict.fromkeys(r['object'] for r in self.results):
            rows = [r for r in self.results if r['object'] == name]
            close = [r['close_s'] for r in rows if r.get('close_s') is not None]
            clear = [r['clearance_cm'] for r in rows if r['clearance_cm'] is not None]
            lines.append(f'{name:<13} {len(rows):>6}  {sum(r["success"] for r in rows):>7}  '
                         f'{(f"{np.median(close):.1f}" if close else "-"):>15}  '
                         f'{sum(len(r["aborts"]) for r in rows):>6}  '
                         f'{(f"{min(clear):.1f}" if clear else "-"):>18}  {sum(c < 0 for c in clear):>7}  '
                         f'{np.median([r.get("arm_travel_rad", 0) for r in rows]):>11.2f} / '
                         f'{np.median([r.get("wrist_travel_rad", 0) for r in rows]):<10.2f}  '
                         f'{max(r.get("max_joint_change_rad", 0) for r in rows):>22.2f}')
        if self.results:
            n = sum(r['success'] for r in self.results)
            lines.append(f'total: {n}/{len(self.results)} hand-overs held by the gripper' + (f' ({note})' if note else ''))
            lines += ['', 'motion in PREGRASP + APPROACH, median per trial (start: first PREGRASP after the hand stopped)',
                      'object        start [s]  returns home  TCP path [m]  TCP rotation [deg]', '-' * 72]
            for name in dict.fromkeys(r['object'] for r in self.results):
                rows = [r for r in self.results if r['object'] == name]
                start = [r['start_s'] for r in rows if r.get('start_s') is not None]
                lines.append(f'{name:<13} {(f"{np.median(start):.1f}" if start else "-"):>9}  '
                             f'{sum(r.get("returns", 0) for r in rows):>12}  '
                             f'{np.median([r.get("tcp_path_m", 0) for r in rows]):>12.2f}  '
                             f'{np.median([r.get("tcp_rot_deg", 0) for r in rows]):>18.0f}')
        else:
            lines = []
        lines += ['', 'grasp pose node  cycles  published  near hand  palm side  collision  off object  '
                  'new grasps, pads on the object', '-' * 104]
        for name, c in self.per_object.items():
            share = lambda k: f'{c[k]} ({100 * c[k] / c["d405"]:.0f}%)' if c['d405'] else str(c[k])
            lines.append(f'{name:<16} {c["d405"]:>9}  {share("published"):>9}  {share("near hand"):>9}  '
                         f'{share("palm side"):>9}  {share("collision"):>9}  {share("off object"):>10}  '
                         + (f'{c["on object"]}/{c["new grasps"]} ({100 * c["on object"] / c["new grasps"]:.0f}%)'
                            if c['new grasps'] else '-'))
        lines += ['', 'republished grasps, drift on the object [mm] median / p90 (n), by age since the cycle frame',
                  'object        ' + ''.join(f'{f"{a:.0f}-{b:.0f} s":>22}' for a, b in DRIFT_AGES)]
        for name, bins in self.drift.items():
            lines.append(f'{name:<13} ' + ''.join(
                f'{(f"{np.median(d):.0f} / {np.percentile(d, 90):.0f} ({len(d)})" if d else "-"):>22}'
                for d in bins.values()))
        text = '\n'.join(lines)
        with open(os.path.join(self.out_dir, 'summary.txt'), 'w', encoding='utf-8') as file:
            file.write(text + '\n')
        self.get_logger().info('results in ' + os.path.normpath(self.out_dir) + '\n' + text)


def main():
    if REAL_MASK:
        cv2.setNumThreads(1)  # Keep the EDT on one core alongside the lockstep workers.
    rclpy.init()
    node = GraspSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
