#!/usr/bin/env python3
"""Grasp simulation, the user and the perception: hands the objects of the bags to the robot, publishes what the
tracker and Hands23 would publish (ground truth + noise) and scores every hand-over. The same for the MuJoCo world
(mujoco_world.py) and the Isaac Sim world (isaac_world.py).

Run unchanged: kalman_hand, hand_state_estimator, distance_handover_estimator (observer), the grasp pose node (HGGD on
the simulated D405 RGB-D, its filters and collision checks) and the grasp executor (PREGRASP, APPROACH, CLOSE, HOLD...)
on the simulated arm and gripper. Replaced by ground truth: RTMW / human_hand_tracker and Hands23 + EfficientTAM.

  tracker   /handover/hand_tracking_raw at every main camera frame (its camera_info), one frame late (RTMW): landmarks
            0, 5, 9, 17 with 2 mm noise, palm normal with 3 deg, the 21 hand points, right hand
  object    /handover/hand_object at the same frames: present while the user holds it, object centre. D405
            detection every 0.25 s on the D405 frame 0.25 s old (Hands23 + outline latency): outline of the visible
            object (/d405/d405/object_mask) when >= MIN_PX of it are in the image, else a main camera detection
  gripper   /NS_1/gripper_controller/set_gripper (SetBool) -> /grasp_sim/gripper
  warm-up   the first HGGD inference blocks the pose node ~10 s (TensorRT / CUDA set-up, laptop): before the trials
            the hand brings the first object under the D405 slowly (no approach for the observer), waits for the
            first grasp pose and goes back
  user      per trial: hand away and empty (the executor re-arms), takes the object, comes to a random hand-over pose
            (palm x 0.45-0.60, y -0.25 - -0.05, z 0.20-0.32 m, as the 50 annotated frames; yaw +-15, tilt +-10 deg) in
            1.6 s, holds it there (3 mm sway), lets go when the executor reaches HOLD (gripper closed for gripper_s),
            goes away, picking up the object if it fell (/grasp_sim/park). Executor in HOME for REOFFER_S while the hand waits (an abort, or the approach not seen):
            back BACK_M and offers it again, as a person would. No grasp within GIVE_TIMEOUT_S: goes away
  present   mode:=present, the D405 bag of 14/10 in simulation: robot still at the start pose, the user shows each
            object to the D405 at PRESENT_S poses 0.2-0.4 m under it (slow moves, no hand-over), to compare the grasp
            pose node with the bag (HGGD runs, share published, filters, grasp centre on the object)
  score     success: at the end of HOLD (OPEN) the object is still in the gripper, within SLIP_M of where it was at
            the let-go relative to the TCP. Also: time from the hand stop to CLOSE, aborts and their reasons, TCP -
            object centre at CLOSE, gripper opening at HOLD, gripper - hand clearance (finger pads vs hand bones and
            palm, < 0: touched), grasp poses received; joint travel in PREGRASP and APPROACH (joints 1-6, and the
            wrist roll joint 7 alone) and the largest change of a joint 1-6 from the start pose: the motion must stay
            predictable for the person, not a reconfiguration of the arm
  grasps    both modes, per object: the grasp pose node's counters (its 'last 5 s' log), the HGGD grasps (new
            source_stamp) with the centre of the finger pads (PAD_CENTRE_M behind the TCP along the approach) within
            ON_OBJECT_M of the object's surface: the object between the pads (exact, also along the camera ray,
            which the 2D contours of the bags could not check). Republished grasps (moved with the object between two
            HGGD grasps): drift of the grasp in the object frame since its HGGD frame, by age
  oracle    grasps:=oracle, control without the perception: the grasp pose node does not run, this node publishes
            ideal grasps (scene.grasp_candidates: collision-free, object between the pads) at the HGGD cadence
            (ORACLE_S, frame ORACLE_LAG_S old), only while the D405 sees the object, with the pose node's filters (cone
            from the TCP, palm side) and choice (clearance from the hand, near the centre of mass; the previous kept
            while >= KEEP of the best),
            republished at every camera frame exactly on the object up to PROPAGATE_S
  motion    per trial, PREGRASP and APPROACH: TCP path length and rotation, returns home, start (first PREGRASP)
            after the hand stopped (< 0: started while it came)
  output    .hand_tmp/grasp_sim/<date>/trials.jsonl and summary.txt; the summary in the log; exits at the end
"""

import json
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
PHASE_ALIAS = ({'CONFIRM': 'PREGRASP', 'FOLLOW': 'PREGRASP', 'DESCEND': 'APPROACH', 'GRIP': 'CLOSE', 'LIFT': 'HOLD'}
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
RELEASE_ON_CLOSE_S = float(os.environ.get('GRASP_SIM_RELEASE_ON_CLOSE_S', '0.5'))   # 10/12: the person lets go this long into the closing (0 = at the lift)
DROP_M, DROP_S = 0.06, 0.5  # let-go from an open palm: down 6 cm along -palm normal in 0.5 s, then away
DRIFT_S = 0.7
TABLE_PALM_Z = -0.012           # mode table: perceived palm landmarks just under the table top (skin ~1.2 cm)
TABLE_UPRIGHT = ()  # objects that stand in table_pose default although they are long and thin
TABLE_LYING = ('screwdriver', 'pen', 'marker')  # rest with the long axis horizontal, the others stand
# orientation test (orient:=grid): yaw x tilt of the hand about its offer pose, deg
ORIENT_GRID = [(y, t) for t in (0.0, -30.0, 30.0) for y in (0.0, -45.0, 45.0, -90.0, 90.0)]
TABLE_POSES = {'pen': ('standing', 'lying'), 'marker': ('standing', 'lying'), 'cup': ('standing', 'lying', 'upside_down'),
               'box': ('standing', 'lying'), 'can': ('standing', 'lying'), 'bottle': ('standing', 'lying')}  # table_pose:=varied
TABLE_HAND_PARK = (0.0, 1.2, 0.4)  # mode table: the physical hand, out of the scene
GIVE_TIMEOUT_S = float(os.environ.get('GRASP_SIM_GIVE_TIMEOUT_S', '25.0'))   # 10/12 evening (faster runs): 15 is enough, the grasp must come within 10 s
CMD_REPEAT_S = 0.5      # 10/12: GRASP_SIM_CMD_EACH_OFFER, the operator repeats "grasp" while the robot waits at HOME (3 s: the person had already withdrawn)
# 14/11 (grasp twin): after a replayed window the person keeps offering, still, this long (2 s = the 12/11 KUKA replay rule)
REPLAY_PATIENCE_S = float(os.environ.get('GRASP_SIM_REPLAY_PATIENCE', '2.0'))
REOFFER_S, BACK_M, BACK_S = 1.5, 0.25, 1.0
STUCK_S = 40.0  # executor not back in HOME this long after a trial: the run ends (arm blocked)
WARM_PALM, WARM_S, WARM_TIMEOUT_S = (0.35, -0.05, 0.12), 8.0, 90.0  # 0.3 m under the D405 at the start pose
SWAY_M, SWAY_HZ = 0.003, 0.4
# 7/12/2026 (the user: "the twin like the real robot, real tracker and real masks, not perfect"): GRASP_SIM_REAL_MASK=<json>
# applies the real detector's errors measured on the user's 50 hand-drawn lab contours (YOLO11s-seg run11_ep1 with the
# pipeline's active-hand rule: .hand_tmp/h2r/out/mask_error_model_active_c0.5.json, tools/mask_error_model.py) to the perfect
# rendered D405 mask, as the H2R bench (bench.real_mask) does: each detection draws one real case; not found -> no detection;
# recall -> the pixels nearest the outline dropped; precision -> the nearest outside pixels added (the bleed onto the hand
# touching the object; 2D distance here, 3D in the bench). Measured 6/12: found 88 %, IoU p10 0.67.
OFFER_AT_TAKE = os.environ.get('GRASP_SIM_OFFER_AT_TAKE', '0') == '1'
# 8/12/2026 (realism audit): GRASP_SIM_TRACKER_RTMW=1: the main camera's tracker as the H2R bench's trk=rtmw on the rendered D455
# depth (rtmw_points); GRASP_SIM_TRK_DROP: share of the tracker frames with no output (19/11 lab bag: 25 748 tracker messages for
# 27 926 D455 frames, 92 %, hand-less frames included: 0.05 is an upper bound of the losses with a hand in view)
TRK_RTMW = os.environ.get('GRASP_SIM_TRACKER_RTMW', '0') == '1'
# 8/12/2026: GRASP_SIM_OBJECT_IN_HAND=1: object_in_hand's outputs for the KUKA-like brain (emulate_oih). OIH_D455_FOUND: share of the
# main camera frames where the D455 crop finds the held object (an assumption, not measured: the D455 detector of the KUKA lab
# confirmed every offer of the 1/12 run); OIH_D405_NOISE_M: noise of the D405 object centre
OIH = os.environ.get('GRASP_SIM_OBJECT_IN_HAND', '0') == '1'
OIH_D455_FOUND = float(os.environ.get('GRASP_SIM_OIH_D455_FOUND', '0.8'))
OIH_D405_NOISE_M = float(os.environ.get('GRASP_SIM_OIH_D405_NOISE_M', '0.005'))
TRK_DROP = float(os.environ.get('GRASP_SIM_TRK_DROP', '0.0'))
TRK_RHO = float(os.environ.get('GRASP_SIM_TRK_RHO', '0.0'))
TRUE_HANDEDNESS = os.environ.get('GRASP_SIM_TRUE_HANDEDNESS', '0') == '1'   # 9/12: the offering hand's side as the handedness   # 9/12: frame-to-frame correlation of the RTMW error (0 = independent)
REAL_MASK = []
RATE_LOG = os.environ.get('GRASP_SIM_RATE_LOG', '0') == '1'
if os.environ.get('GRASP_SIM_REAL_MASK'):
    REAL_MASK = [r for r in json.load(open(os.environ['GRASP_SIM_REAL_MASK'])) if not r.get('none')]


def real_mask_2d(mask, rng):
    """mono8 perfect mask -> the detector-like mask (uint8 0/255) or None (not found)."""
    from scipy import ndimage
    r = REAL_MASK[int(rng.integers(len(REAL_MASK)))]
    if not r['found']:
        return None
    gt = mask > 0
    k = int(gt.sum())
    din = ndimage.distance_transform_edt(gt) + rng.uniform(0, 1.5, gt.shape)
    out = gt.copy()
    n_drop = int(round((1.0 - r['recall']) * k))
    if n_drop > 0:
        idx = np.flatnonzero(gt)
        out.flat[idx[np.argsort(din.flat[idx])[:n_drop]]] = False
    kept = int(out.sum())
    n_add = int(round(kept * (1.0 / max(r['precision'], 0.2) - 1.0)))
    if n_add > 0 and kept:
        dout = ndimage.distance_transform_edt(~gt) * (1.0 + rng.uniform(0, 0.3, gt.shape))
        idx = np.flatnonzero(~gt)
        out.flat[idx[np.argsort(dout.flat[idx])[:n_add]]] = True
    return out.astype(np.uint8) * 255


# 15/11: real still-hand noise (grasp_twin/noise_bank.py): GRASP_SIM_NOISE_BANK=<npz> replaces the synthetic sway of a still hand
NOISE_BANK = None
if os.environ.get('GRASP_SIM_NOISE_BANK'):
    _z = np.load(os.environ['GRASP_SIM_NOISE_BANK'], allow_pickle=True)
    NOISE_BANK = (list(_z['t']), list(_z['dp']), list(_z['e']))
SLIP_M = 0.03
MULTI_PIECE = os.environ.get('GS_MULTI_PIECE', '0') == '1'  # object outline with all its pieces (see detect)
PRESERVE_HOLES = os.environ.get('GS_PRESERVE_HOLES', '0') == '1'
EMPTY_WIDTH_M = 0.002
PRESENT_MOVE_S, PRESENT_HOLD_S = 3.0, 6.0
ON_OBJECT_M = 0.01
PAD_CENTRE_M = 0.0185  # Franka hand: TCP 0.1034 m from the flange, finger pads 0.058-0.112 m
DRIFT_AGES = ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0))
COUNTERS = ('d405', 'published', 'near hand', 'palm side', 'collision', 'off object', 'filtered', 'no grasp')
READY = ('grasp backend: HGGD', 'Grasp executor ready', 'Handover control started')
NEAR = ('PREGRASP', 'APPROACH', 'CLOSE', 'HOLD')
ORACLE_S, ORACLE_LAG_S, PROPAGATE_S, VALIDITY_S, KEEP = 0.3, 0.25, 1.0, 0.3, 0.8  # handover_grasp.py pose defaults
APPROACH_COS, PALM_COS = np.cos(np.radians(60.0)), np.cos(np.radians(70.0))  # approach_thresh_deg, palm_approach_deg


def stamp_s(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def min_jerk(p0, p1, s):
    s = float(np.clip(s, 0.0, 1.0))
    return p0 + (p1 - p0) * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)


def segment_distance(a0, a1, b0, b1):
    """Distance between the segments a0-a1 and b0-b1 (closest points, Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = a1 - a0, b1 - b0, a0 - b0
    a, e, f, c, b = d1 @ d1, d2 @ d2, d2 @ r, d1 @ r, d1 @ d2
    denom = a * e - b * b
    s = float(np.clip((b * f - c * e) / denom, 0.0, 1.0)) if denom > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0.0 or t > 1.0:
        t = float(np.clip(t, 0.0, 1.0))
        s = float(np.clip((t * b - c) / a, 0.0, 1.0))
    return float(np.linalg.norm(a0 + s * d1 - b0 - t * d2))


SWAY_SPREAD = float(os.environ.get('GRASP_SIM_SWAY_SPREAD', '0'))  # log-normal spread of the sway std per trial (see sway_at)

class GraspSim(Node):

    def __init__(self):
        super().__init__('grasp_sim')
        objects = self.declare_parameter('objects', ','.join(o for o in scene.OBJECTS if not scene.OBJECTS[o].get('table_only'))
                                         ).value.split(',')
        trials = int(self.declare_parameter('trials', 3).value)
        self.mode = self.declare_parameter('mode', 'handover').value  # handover | present | table
        self.oracle = self.declare_parameter('grasps', 'hggd').value == 'oracle'
        # Hands23 on the D405: one detection every detect_s, on a frame detect_lag_s old (laptop: 0.25 / 0.25;
        # 5090 with the fast Hands23 of .hand_tmp/grasp_fast: ~0.1 / 0.075)
        self.detect_s = float(self.declare_parameter('detect_s', DETECT_S).value)
        self.detect_lag_s = float(self.declare_parameter('detect_lag_s', DETECT_S).value)
        # dynamic hand-over: when the executor starts APPROACH the hand moves drift_m (random horizontal direction,
        # +-30 % vertical) in DRIFT_S, as a person adjusting the offer while the robot comes (0: the hand holds still)
        self.drift_m = float(self.declare_parameter('drift_m', 0.0).value)
        self.chosen = None                  # oracle: (object, candidate index, source time)
        self.tcp_last = None                # (position, rotation) of the TCP, motion metrics
        self.seed = int(self.declare_parameter('seed', 0).value)
        # hand_replay: npz of .hand_tmp/grasp_sim/hand_replay_from_bag.py. While the hand gives, its motion is the real
        # palm motion of the bag (high-pass: the waiting hand's tremor and drift, <= 5 cm) instead of the sine sway,
        # and the tracker output stops where the bag's tracker had lost the hand (occlusion)
        path = self.declare_parameter('hand_replay', 'none').value
        self.replay, self.replay_abs = None, None
        self.sway_m = float(self.declare_parameter('sway_m', SWAY_M).value)    # the giving hand's sway: amplitude [m] and frequency
        self.sway_hz = float(self.declare_parameter('sway_hz', SWAY_HZ).value)
        if path != 'none':
            z = np.load(path)
            wins = self.declare_parameter('hand_replay_windows', 'none').value
            wins = '' if wins in ('none', None) else wins
            if 'p' in z and wins:
                # 12/11/2026 (the user: "today's data on the Franka and the KUKA, compared"): the palm motion of a KUKA lab run, one window
                # of the record per trial (cycled), from its start, shifted onto the trial's give position (hand_replay_kuka.py)
                self.replay_wins = []
                # GRASP_SIM_CELL=kuka with 'n' / 'l' in the npz: absolute palm AND orientation of the record (tracker normal and
                # longitudinal = the hand frame's z and x), not shifted: the hand where it was in front of the KUKA
                self.replay_absolute = scene.CELL == 'kuka' and 'n' in z and 'l' in z
                for w in wins.split(','):
                    a_, b_ = map(float, w.split(':'))
                    k = (z['t'] >= a_) & (z['t'] <= b_)
                    Rs = None
                    if self.replay_absolute:
                        nz = z['n'][k] / np.linalg.norm(z['n'][k], axis=1, keepdims=True)
                        lx = z['l'][k] - np.sum(z['l'][k] * nz, axis=1, keepdims=True) * nz
                        lx /= np.linalg.norm(lx, axis=1, keepdims=True)
                        Rs = np.stack([lx, np.cross(nz, lx), nz], axis=2)
                    self.replay_wins.append((z['t'][k] - z['t'][k][0], z['p'][k], z['ok'][k], Rs))
                    # 15/11 (grasp twin, as the KUKA twin): the tracker palm of the bag beside the real hand (true_hand.py)
                    self.replay_trk = getattr(self, 'replay_trk', []) + [z['p_tracker'][k] if 'p_tracker' in z else None]
                self.replay_abs = self.replay_wins[0]
                path = 'none'
            elif 'p' in z:  # absolute palm trajectory of the bag (hand_abs_*.npz): the hand gives where the real hand was
                inw = z['inw']
                a = int(np.flatnonzero(inw & (z['t'] >= 27.3))[0])  # the 21 s stay in the workspace of the bag 0610
                b = a + int(np.searchsorted(z['t'][a:], z['t'][a] + 20.0))
                self.replay_abs = (z['t'][a:b] - z['t'][a], z['p'][a:b], z['ok'][a:b])
                path = 'none'
        if path != 'none':
            dt = float(np.median(np.diff(z['t'])))
            k = max(1, int(round(2.0 / dt)))  # 2 s moving average = the slow, intended motion
            dp = z['dp'] - np.stack([np.convolve(z['dp'][:, i], np.ones(k) / k, mode='same') for i in range(3)], 1)
            n = np.linalg.norm(dp, axis=1, keepdims=True)
            self.replay = (z['t'], dp * np.minimum(1.0, 0.05 / np.maximum(n, 1e-9)), z['ok'])
        self.rng = np.random.default_rng(self.seed)
        self.table_pose = self.declare_parameter('table_pose', 'default').value  # default | varied | edge
        # hand orientation: 'random' (yaw +-15, tilt +-10 deg) | 'grid': per object, trial k takes yaw / tilt k of ORIENT_GRID
        self.orient = self.declare_parameter('orient', 'random').value
        self.plan = [o for _ in range(trials) for o in objects]
        # 2/12 (the user): GRASP_SIM_OFFERS=k: each object offered k times in different ways (palm / fist / pinch), the hands alternating
        # (scene.offer_plan); 'trials' then repeats the whole list. GRASP_SIM_GIVE_Y=lo,hi: the give positions' y range
        self.offer_plan = None
        if scene.OFFERS_K:
            rng_o = np.random.default_rng([self.seed if hasattr(self, 'seed') else 0, 99])
            plan, offers = [], []
            for _ in range(trials):
                for o in objects:
                    for mode, side in scene.offer_plan(o, scene.OFFERS_K, rng_o):
                        plan.append(o)
                        offers.append((mode, side))
            self.plan, self.offer_plan = plan, offers
        self.offer_pub = self.create_publisher(String, '/grasp_sim/offer', 10)
        # 9/12/2026: the KUKA-like brain waits for a new command after every grasp ('gripper re-armed: waiting for a new command',
        # as in the lab, where the operator says "Kuka, grasp" for each object). GRASP_SIM_CMD_EACH_OFFER=1: the person says
        # 'grasp' (/handover/command) at every new offer, so the trials after the first are not left at HOME.
        self.cmd_each_offer = os.environ.get('GRASP_SIM_CMD_EACH_OFFER', '0') == '1'
        self.cmd_pub = self.create_publisher(String, '/handover/command', 10) if self.cmd_each_offer else None
        # 2/12: the world's choice of the hand (the left one mirrored): the perception follows it
        self.create_subscription(String, '/grasp_sim/offer', self.on_world_offer, 10)
        self.out_dir = os.path.join(os.environ.get('GRASP_SIM_OUT') or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '.hand_tmp', 'grasp_sim'),
                                    time.strftime('%Y%m%d_%H%M%S'))  # 1/12: GRASP_SIM_OUT (gemello del lab: risultati/sim)
        os.makedirs(self.out_dir, exist_ok=True)
        self.candidates = {o: self.load_candidates(o) for o in objects} if self.oracle else {}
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
        self.source = None                  # source_stamp of the last HGGD grasp
        self.counted = None                 # object the grasp pose node's counters go to
        self.per_object = {o: dict.fromkeys(COUNTERS + ('hggd grasps', 'on object'), 0) for o in objects}
        self.first_local = None             # (source, grasp in the object frame at its HGGD frame)
        self.drift = {o: {b: [] for b in DRIFT_AGES} for o in objects}  # [mm] by age bin

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.raw_pub = self.create_publisher(HandTrackingRaw, '/handover/hand_tracking_raw', 10)
        self.obj_pub = self.create_publisher(HandObjectState, '/handover/hand_object', 10)
        self.hand_pub = self.create_publisher(PoseStamped, '/grasp_sim/hand_target', 10)
        self.held_pub = self.create_publisher(String, '/grasp_sim/held', 10)
        self.gripper_pub = self.create_publisher(Bool, '/grasp_sim/gripper', 10)
        self.park_pub = self.create_publisher(Empty, '/grasp_sim/park', 10)
        self.arm_home_pub = self.create_publisher(Empty, '/grasp_sim/arm_home', 10)
        self.place_pub = self.create_publisher(PoseStamped, '/grasp_sim/place', 10)
        self.grasp_pub = self.create_publisher(GraspPose, '/handover/grasp_pose', 10)  # grasps:=oracle only
        self.create_service(SetBool, '/NS_1/gripper_controller/set_gripper', self.on_gripper)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_frame, qos_profile_sensor_data)
        self.create_subscription(Image, '/d405/d405/object_mask', self.on_mask, qos_profile_sensor_data)
        if OIH:   # 8/12: what object_in_hand (YOLO on the D405 and on the D455 crop) gives the KUKA-like brain
            from std_msgs.msg import Int8
            from geometry_msgs.msg import PointStamped
            self._Int8, self._PS = Int8, PointStamped
            self.oih_pub = {k: self.create_publisher(Int8, f'/handover/{k}', 10) for k in ('d405_hold', 'd455_hold')}
            self.oih_pt = {k: self.create_publisher(PointStamped, f'/handover/{k}', 10) for k in ('d405_object', 'd405_hand')}
            self.oih_d455 = self.create_publisher(HandObjectState, '/handover/d455_object', 10)
            self._oih_det_t = -1.0
        if TRK_RTMW:   # 8/12: the D455's rendered depth for the RTMW emulation of the tracker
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
        self.get_logger().info(f'{len(self.plan)} hand-overs ({", ".join(objects)}), waiting for HGGD and the executor')

    # ------------------------------------------------------------ inputs
    def on_log(self, msg):
        self.ready.update(k for k in READY if k in msg.msg and 'not available' not in msg.msg)
        if self.oracle:
            self.ready.add(READY[0])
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
            self.trial['close_s'] = round(t - self.trial['give_t'], 2) if self.trial.get('give_t') else None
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
            self.trial['width_mm'] = round(1000 * float(self.fingers.sum()), 1)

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
        self.source = source  # a new HGGD grasp: its centre against the object's surface
        q = msg.pose.orientation
        p = (np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
             - PAD_CENTRE_M * scene.quat_matrix((q.w, q.x, q.y, q.z))[:, 2])
        stats = self.per_object[self.counted]
        stats['hggd grasps'] += 1
        stats['on object'] += scene.object_distance(self.counted, obj[1].T @ (p - obj[0])) <= ON_OBJECT_M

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

    def replay_at(self, t):
        """(palm offset, tracker had the hand) of the bag at the time of this give; (0, True) outside it"""
        if self.replay_abs is not None and self.state == 'GIVE' and self.trial is not None:
            return self.abs_at(t)
        if self.replay is None or self.state != 'GIVE' or self.trial is None:
            return np.zeros(3), True
        tb, dp, ok = self.replay
        span = tb[-1] - 15.0
        x = (t - self.state_t) + float(np.random.default_rng([self.seed, self.trial['n'], 7]).uniform(0.0, span))
        i = min(int(np.searchsorted(tb, x)), len(tb) - 1)
        return dp[i], bool(ok[i])

    def perturb_at(self, t):
        """15/11 (the user: grasps must hold also with a moving hand / the noise of a hand held in the air) on the replayed real hand:
        GRASP_SIM_TREMOR_M (std, Ornstein-Uhlenbeck per axis, correlation 1 / (2 pi GRASP_SIM_TREMOR_HZ)) and GRASP_SIM_DRIFT_M (a
        min-jerk move of that length in a random horizontal direction, from GRASP_SIM_DRIFT_T0 s into the give, lasting
        GRASP_SIM_DRIFT_S s). A new draw per trial and seed."""
        std, drift = float(os.environ.get('GRASP_SIM_TREMOR_M', '0')), float(os.environ.get('GRASP_SIM_DRIFT_M', '0'))
        out = np.zeros(3)
        if self.trial is None or (std <= 0.0 and drift <= 0.0):
            return out
        n = self.trial.get('n', 0)
        if getattr(self, '_pt_trial', None) != n:
            self._pt_trial, self._pt_t = n, t
            self._pt_rng = np.random.default_rng([self.seed, n, 11])
            self._pt = self._pt_rng.normal(0.0, std, 3) if std > 0 else np.zeros(3)
            a = self._pt_rng.uniform(0.0, 2.0 * np.pi)
            self._pt_dir = np.array([np.cos(a), np.sin(a), 0.0])
            self.trial['perturb'] = dict(tremor_mm=round(1000 * std, 1), drift_mm=round(1000 * drift, 1))
        if std > 0.0:
            tau = 1.0 / (2.0 * np.pi * max(float(os.environ.get('GRASP_SIM_TREMOR_HZ', '1.5')), 1e-3))
            dt = max(0.0, t - self._pt_t)
            a = np.exp(-dt / tau)
            self._pt = a * self._pt + np.sqrt(1.0 - a * a) * std * self._pt_rng.normal(size=3)
            out += self._pt
        self._pt_t = t
        if drift > 0.0:
            t0, T = float(os.environ.get('GRASP_SIM_DRIFT_T0', '2.0')), float(os.environ.get('GRASP_SIM_DRIFT_S', '3.0'))
            u = float(np.clip((t - self.state_t - t0) / max(T, 1e-3), 0.0, 1.0))
            out += drift * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5) * self._pt_dir
        return out

    def sway_at(self, t):
        """Random sway of the giving hand: Ornstein-Uhlenbeck per axis, stationary std sway_m, correlation time 1 / (2 pi sway_hz)
        (0.4 Hz -> 0.4 s), a new sequence for every trial and seed (a real hand is not periodic)"""
        tau = 1.0 / (2.0 * np.pi * max(self.sway_hz, 1e-3))
        if getattr(self, '_ou_trial', None) != (self.trial or {}).get('n'):
            self._ou_trial, self._ou_t = (self.trial or {}).get('n'), t
            self._ou_rng = np.random.default_rng([self.seed, (self.trial or {}).get('n', 0), 3])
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

    def bank_at(self, t):
        """15/11 (the user: the noise of the real runs' hands, CSVs and bags): GRASP_SIM_NOISE_BANK (grasp_twin/noise_bank.py) = real still
        offers (hand motion dp about its mean, tracker error e). Per trial a random sequence of segments (seeded), joined by 0.3 s
        cross-fades, from the start of the give: (dp, e) at t."""
        n = (self.trial or {}).get('n', 0)
        if getattr(self, '_bk_trial', None) != n:
            rng = np.random.default_rng([self.seed, n, 13])
            T, DP, E = NOISE_BANK
            ts, dps, es, t0 = [], [], [], 0.0
            while t0 < 60.0:
                k = int(rng.integers(len(T)))
                ts.append(T[k] + t0); dps.append(DP[k]); es.append(E[k]); t0 += float(T[k][-1]) - 0.3
            self._bk = (ts, dps, es)
            self._bk_trial = n
        ts, dps, es = self._bk
        x = max(0.0, t - self.state_t)
        out_p, out_e, wsum = np.zeros(3), np.zeros(3), 0.0
        for tk, dk, ek in zip(ts, dps, es):
            if tk[0] <= x <= tk[-1]:
                w = min(1.0, (x - tk[0]) / 0.3, (tk[-1] - x) / 0.3) + 1e-6
                i = min(int(np.searchsorted(tk, x)), len(tk) - 1)
                out_p += w * dk[i]; out_e += w * ek[i]; wsum += w
        return (out_p / wsum, out_e / wsum) if wsum > 0 else (np.zeros(3), np.zeros(3))

    def tracker_err(self, t):
        """Bag tracker palm minus real hand at this give's replay time (+ one frame: the sim publishes the frame after), or None."""
        if NOISE_BANK and self.state == 'GIVE' and not getattr(self, 'replay_wins', None) and self.trial is not None:
            return self.bank_at(t + 0.033)[1]
        if os.environ.get('GRASP_SIM_TRACKER_FROM_BAG', '0') != '1' or not getattr(self, 'replay_wins', None) or self.state != 'GIVE':
            return None
        w = (self.trial['n'] - 1) % len(self.replay_wins)
        trk = self.replay_trk[w] if w < len(getattr(self, 'replay_trk', [])) else None
        if trk is None:
            return None
        tb, pb = self.replay_wins[w][0], self.replay_wins[w][1]
        x = min(t - self.state_t, tb[-1])
        i = min(int(np.searchsorted(tb, x)), len(tb) - 1)
        j = min(int(np.searchsorted(tb, x + 0.033)), len(tb) - 1)
        return trk[j] - pb[i]

    def abs_at(self, t):
        """(palm position, tracker had the hand) of the absolute bag trajectory, looped, shifted onto the trial's give position"""
        tb, pb, ok = self.replay_abs[:3]
        if getattr(self, 'replay_wins', None):  # 12/11: the trial's window, played once (then held at its end)
            tb, pb, ok, Rs = self.replay_wins[(self.trial['n'] - 1) % len(self.replay_wins)]
            x = min(t - self.state_t, tb[-1])
            if self.replay_absolute:
                i = min(int(np.searchsorted(tb, x)), len(tb) - 1)
                self.replay_R = Rs[i]
                return pb[i], bool(ok[i])
        else:
            x = (t - self.state_t) % tb[-1]
        i = min(int(np.searchsorted(tb, x)), len(tb) - 1)
        # 14/11 (grasp twin): GRASP_SIM_REPLAY_ANCHOR=end puts the window's END on the give position (the offer pose where the person holds
        # the object; the window starts 1 s before CONFIRM, while the real hand is still arriving): the real arrival, the real offer
        anchor = pb[-1] if os.environ.get('GRASP_SIM_REPLAY_ANCHOR', 'start') == 'end' else pb[0]
        return pb[i] - anchor + self.motion[3], bool(ok[i])

    def hand_label(self):
        """9/12 (GRASP_SIM_TRUE_HANDEDNESS=1): the side of the hand that offers (trial['hand_side']) as the tracker's handedness; the
        KUKA-like brain's tracker stages check the palm's chirality with it (a left hand called right was never tracked). Default
        right, as before."""
        if TRUE_HANDEDNESS and self.trial is not None and self.trial.get('hand_side') == 'l':
            return RAW.HAND_LEFT
        return RAW.HAND_RIGHT

    def on_main_depth(self, msg):
        self.main_depth.append((stamp_s(msg), np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)))

    def rtmw_points(self, pts, t):
        """8/12/2026 (realism, GRASP_SIM_TRACKER_RTMW=1): the lab tracker on the main camera (franka_thales_experiments hand_tracker:
        RTMW's 2D keypoint + the aligned depth AT THAT PIXEL), as the H2R bench's trk=rtmw (hand_complete.rtmw): a hidden
        keypoint (the rendered depth more than 1.5 cm in front of it) gets 4 px of 2D noise and the depth of the surface in front
        (the object, the other fingers), a visible one 1.5 px and the skin's depth; a pixel with no depth takes the median of the
        others; + 2 mm. None: dropped this frame (GRASP_SIM_TRK_DROP) or no depth image."""
        if not self.main_depth or self.rng.uniform() < TRK_DROP:
            if RATE_LOG:
                self.rate_stats['why_drop'] = self.rate_stats.get('why_drop', 0) + 1
            return None
        ts, z = min(self.main_depth, key=lambda m: abs(m[0] - t))
        if abs(ts - t) > 0.05:
            if RATE_LOG:
                self.rate_stats['why_depth_old'] = self.rate_stats.get('why_depth_old', 0) + 1
                self.rate_stats['depth_lag_ms'] = round(1e3 * (t - ts))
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

    def on_mask(self, msg):
        self.masks.append((stamp_s(msg), np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)))

    # ------------------------------------------------------------ perception (ground truth)
    def on_frame(self, info):
        """Main camera frame: the tracker output of the previous frame goes out now (RTMW latency)."""
        # 9/12 (the user: the twin's tracker, mask and rates at least those of the real KUKA runs): GRASP_SIM_RATE_LOG=1 logs
        # every 5 s of wall time the frames received, the tracker messages sent and the callback's wall time
        if RATE_LOG:
            w0 = time.monotonic()
            self._on_frame(info)
            rs = self.rate_stats
            rs['frames'] += 1
            rs['ms'] += 1e3 * (time.monotonic() - w0)
            if w0 - rs['t0'] > 5.0:
                self.get_logger().info(f"rates: frames {rs['frames']}, tracker sent {rs['sent']}, no history {rs['nohist']}, "
                                       f"rtmw none {rs['none']} (drop {rs.get('why_drop', 0)}, depth old {rs.get('why_depth_old', 0)}, lag {rs.get('depth_lag_ms')} ms), "
                                       f"on_frame {rs['ms'] / max(rs['frames'], 1):.1f} ms")
                self.rate_stats = dict(t0=w0, frames=0, sent=0, nohist=0, none=0, ms=0.0)
            return
        self._on_frame(info)

    def _on_frame(self, info):
        if self.pending is not None:
            for msg in self.pending:
                (self.raw_pub if isinstance(msg, HandTrackingRaw) else self.obj_pub).publish(msg)
            if RATE_LOG:
                self.rate_stats['sent'] += 1
        self.pending = None
        t = stamp_s(info)
        past = min(self.history, key=lambda h: abs(h[0] - t), default=None)
        if past is None or abs(past[0] - t) > 0.05 or not self.replay_at(t)[1]:
            if RATE_LOG:
                self.rate_stats['nohist'] += 1
            return  # (replay: the tracker lost the hand here)
        _, p, R, held = past
        posture = scene.hand_posture(held) if held else self.posture()
        lp = self.live_pts
        local = lp[1] if (lp is not None and abs(lp[0] - t) < 0.1) else self.points[posture]   # the visible hand's own points
        pts = p + local @ R.T
        err = self.tracker_err(t)
        if TRK_RTMW and err is None:   # 8/12: the RTMW emulation instead of the 2 mm gaussian
            pr = self.rtmw_points(pts, t)
            if pr is None:
                if RATE_LOG:
                    self.rate_stats['none'] += 1
                return   # the tracker gave nothing this frame
            pts = pr
            noisy = pts[list(LANDMARKS)]
        elif err is not None:
            # 15/11 (GRASP_SIM_TRACKER_FROM_BAG=1, the grasp twin as the KUKA one): what the robot sees of the hand is the REAL
            # tracker of the bag (its jitter, its jumps, its 65 ms of latency: the bag's palm minus the real hand), not the gaussian
            pts = pts + err
            noisy = pts[list(LANDMARKS)]
        else:
            noisy = pts[list(LANDMARKS)] + self.rng.normal(0.0, NOISE_M, (4, 3))
        axis = self.rng.normal(0.0, 1.0, 3)
        n = R[:, 2] + np.tan(self.rng.normal(0.0, NORMAL_NOISE_RAD)) * np.cross(R[:, 2], axis) / np.linalg.norm(axis)
        n /= np.linalg.norm(n)
        raw = RAW(header=info.header, tracking_state=RAW.TRACKING_FULL, landmark_ids=list(LANDMARKS),
                  positions=[Point(x=float(a), y=float(b), z=float(c)) for a, b, c in noisy], valid=[True] * 4,
                  measurement_type=[RAW.DIRECT] * 4, handedness=self.hand_label(), handedness_score=1.0,
                  palm_plane_valid=True, palm_plane_normal=Vector3(x=n[0], y=n[1], z=n[2]),
                  palm_anchor_cross=Vector3(x=n[0], y=n[1], z=n[2]),
                  hand_points=[Point(x=float(a), y=float(b), z=float(c)) for a, b, c in pts])
        raw.header.frame_id = 'base'

        obj = HandObjectState(header=raw.header, physical_hand=self.hand_label(), valid=True, object_present=bool(held))
        if held:
            o = self.pose('grasp_sim_object')
            if o is not None:
                obj.object_centroid_3d = Point(x=float(o[0][0]), y=float(o[0][1]), z=float(o[0][2]))
            obj.object_confidence = 1.0
            obj.dimensions = Vector3(**dict(zip('xyz', map(float, scene.OBJECTS[held]['dimensions']))))
            self.detect(t)
            if self.detection is not None:
                obj.gripper_camera = True
                det_t, contour = self.detection
                obj.detection_stamp.sec, obj.detection_stamp.nanosec = divmod(int(round(det_t * 1e9)), 1_000_000_000)
                obj.detection_contour_px = contour
            else:
                obj.detection_stamp = info.header.stamp
            if self.oracle:
                self.oracle_grasp(t, info.header.stamp, held, p, R)
        if OIH:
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
            self.oih_d455.publish(obj)
        self.oih_pub['d455_hold'].publish(self._Int8(data=1 if found455 else 2))
        if self.detect_t == self._oih_det_t:
            return   # no new D405 frame this time
        self._oih_det_t = self.detect_t
        in_view = self.in_d405(palm)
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
        if self.mode == 'table' and self.state in ('TAKE', 'COME', 'BACK'):
            # table: Hands23 on the D405 only once the perceived hand has stopped. The pose node moves its grasps with
            # the palm since their frame (right in a hand-over); here the object lies still while the perceived hand
            # arrives: grasps of that time were shifted by the 0.3-0.5 m of the arrival (sim 29/10)
            self.detection = None
            return
        self.detect_t = t
        frame = min(self.masks, key=lambda m: abs(m[0] - (t - self.detect_lag_s)), default=None)
        self.detection = None
        if frame is None or abs(frame[0] - (t - self.detect_lag_s)) > 0.05 or np.count_nonzero(frame[1]) < MIN_PX:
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

    # ------------------------------------------------------------ ideal grasps (grasps:=oracle)
    def load_candidates(self, name):
        """scene.grasp_candidates of the object, cached in .hand_tmp/grasp_sim (the cup takes ~45 s)."""
        path = os.path.join(self.out_dir, '..', f'oracle_{name}.npz')
        if not os.path.exists(path):
            self.get_logger().info(f'ideal grasps of the {name}: computing (once)')
            c = scene.grasp_candidates(name)
            np.savez(path, p=np.array([g[0] for g in c]), R=np.array([g[1] for g in c]),
                     width=np.array([g[2] for g in c]), clear=np.array([g[3] for g in c]))
        data = dict(np.load(path))
        self.get_logger().info(f'ideal grasps of the {name}: {len(data["p"])}')
        return data

    def oracle_grasp(self, t, stamp, held, palm, R_hand):
        """Every ORACLE_S while the D405 sees the object: the grasp the pose node would choose with a perfect
        detector; at every frame the chosen one, exactly on the object, up to PROPAGATE_S after its frame."""
        obj, tcp = self.pose('grasp_sim_object'), self.pose('fr3_hand_tcp')
        if obj is None or tcp is None:
            return
        c = self.candidates[held]
        if not len(c['p']):  # no collision-free grasp of this object in this hand (sim 31/10: the watch held by its strap)
            return
        p = obj[0] + c['p'] @ obj[1].T
        a = np.einsum('ij,njk->nik', obj[1], c['R'])[:, :, 2]
        if self.detection is not None and (self.chosen is None or t - self.chosen[2] >= ORACLE_S):
            v = p - tcp[0]
            v /= np.linalg.norm(v, axis=1)[:, None]
            ok = (np.einsum('ij,ij->i', a, v) >= APPROACH_COS) & (a @ -R_hand[:, 2] >= PALM_COS)
            # clearance from the hand, and near the centre of mass (object origin): a grasp on the screwdriver's shaft
            # 10 cm away let it turn between the pads at the let-go (sim 28/10, 2 of 2 dropped)
            score = np.where(ok, np.minimum(c['clear'], 0.04) / 0.04
                             + np.maximum(0.0, 1.0 - np.linalg.norm(c['p'], axis=1) / 0.10), -np.inf)
            best = int(np.argmax(score))
            keep = (self.chosen is not None and self.chosen[0] == held and ok[self.chosen[1]]
                    and score[self.chosen[1]] >= KEEP * score[best])
            if np.isfinite(score[best]):
                self.chosen = (held, self.chosen[1] if keep else best, t - ORACLE_LAG_S)
        if self.chosen is None or self.chosen[0] != held or not 0.0 <= t - self.chosen[2] <= PROPAGATE_S:
            return
        i = self.chosen[1]
        msg = GraspPose(width=float(c['width'][i]), score=1.0, confidence=1.0, gripper_camera=True)   # 10/12: score 1 (was the clearance in m: under the brain's re-offer 0.35, the ideal grasp never descended)
        msg.header.stamp, msg.header.frame_id = stamp, 'base'
        msg.source_stamp.sec, msg.source_stamp.nanosec = divmod(int(round(self.chosen[2] * 1e9)), 1_000_000_000)
        msg.valid_until.sec, msg.valid_until.nanosec = divmod(int(round((t + VALIDITY_S) * 1e9)), 1_000_000_000)
        q = scene.matrix_quat(obj[1] @ c['R'][i])
        msg.pose.position = Point(x=float(p[i][0]), y=float(p[i][1]), z=float(p[i][2]))
        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(float, q)
        self.grasp_pub.publish(msg)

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
        o = scene.OBJECTS[name]
        gy = tuple(float(v) for v in os.environ.get('GRASP_SIM_GIVE_Y', '-0.25,-0.05').split(','))
        person = os.environ.get('GRASP_SIM_PERSON', 'kuka') == 'kuka'
        # 2/12: with the standing person, the give point at elbow height (0.30-0.40 m over the table: a person offers there, not at the hip)
        gz = tuple(float(v) for v in os.environ.get('GRASP_SIM_GIVE_Z', '0.40,0.52' if person else '0.20,0.32').split(','))
        if person and 'GRASP_SIM_GIVE_Y' not in os.environ:
            # the user's own offers (bag skeletons): the wrist 0.36 m ahead of and 0.20 m below the shoulder: standing at the table's edge,
            # the palm at y -0.27 .. -0.15 and 0.40-0.52 m over the table
            gy = (-0.27, -0.15)
        palm = np.array([rng.uniform(0.45, 0.60), rng.uniform(*gy), rng.uniform(*gz)])
        yaw, tilt = rng.uniform(-15.0, 15.0), rng.uniform(-10.0, 10.0)
        offer, bag_pose = None, None
        plan = self.offer_plan[len(self.results)] if self.offer_plan is not None else None
        if plan is None and person:
            # 2/12 (the user: "you show the back of the hand"): with the person, the hand is decided HERE with its orientation (the world
            # no longer swaps it): the object's own way, the hands alternating from one trial to the next
            plan = (scene.MODE_OF.get(scene.hand_posture(name).replace('_l', ''), 'palm'), 'l' if len(self.results) % 2 else 'r')
            if os.environ.get('GRASP_SIM_SIDE') in ('l', 'r'):   # 10/12: one hand only (diagnosis)
                plan = (plan[0], os.environ['GRASP_SIM_SIDE'])
            scene.OFFER.pop(name, None)
        if plan is not None:   # 2/12: this trial's way of offering (scene.OFFER, also sent to the world)
            mode, side = plan
            offer = scene.offer_set(name, mode, side, rng)
            if offer is not None:
                o = dict(o, palm=offer['palm'])
                op = scene.offer_pose_person(mode, side, rng, name) if person and os.environ.get('GRASP_SIM_BAG_OFFERS', '1') == '1' else None
                if op is not None:   # 2/12: the user's own offer from the bags, the person facing the robot
                    offer = dict(offer, stand=op['stand'], facing=op['facing'])
                    bag_pose = (op['palm'], op['R'])
                msg_ = String(data=json.dumps(dict(offer, object=name)))
                # 7/12/2026 (FR3 twin, 'joint 6' reflexes at +3.9..+4.4 rad/s 0.1 s after OFFER): the world switched the person to
                # the next trial's hand at once, while the FR3 was still at the previous hand-over (OPEN): the new arm was placed
                # through links 6/7 (contacts of 6-16 kN), the wrist thrown, the reflex. A real person does not. GRASP_SIM_OFFER_AT_TAKE=1:
                # the new offer goes to the world only when the hand takes the object (state TAKE: the executor is back HOME)
                if OFFER_AT_TAKE:
                    self._pending_offer = msg_
                else:
                    self.offer_pub.publish(msg_)
                    self._say_grasp()
        if self.orient == 'grid':
            k = sum(1 for r in self.results if r['object'] == name)
            yaw, tilt = ORIENT_GRID[k % len(ORIENT_GRID)]
        R = scene.hand_rotation(o['palm'], palm, yaw, tilt)
        if person:   # the hand as the person offers it (scene.hand_rotation_person), the hand of the offer when one is given
            R = scene.hand_rotation_person(o['palm'], palm, (offer or {}).get('side', 'r'), yaw, tilt)
            if bag_pose is not None:
                palm, R = np.asarray(bag_pose[0], float).copy(), np.asarray(bag_pose[1], float)
        if getattr(self, 'replay_absolute', False):  # 12/11: the give position and orientation = the first sample of the trial's window
            _, pb, _, Rs = self.replay_wins[len(self.results) % len(self.replay_wins)]
            palm, R = pb[0].copy(), Rs[0]
        place, pose = None, 'default'
        if self.mode == 'table':  # the object at rest on the table; the hand only perceived, palm up under it
            palm[2] = TABLE_PALM_Z
            R = scene.hand_rotation('UP', palm, yaw, 0.0)
            lying = np.column_stack([R[:, 2], np.cross(R[:, 1], R[:, 2]), R[:, 1]])  # long axis horizontal
            R_obj = lying if name in TABLE_LYING and name not in TABLE_UPRIGHT else R
            if self.table_pose == 'varied':  # robustness: random turn on the table and a random resting pose
                pose = rng.choice(TABLE_POSES.get(name, ('rest',)))
                R_obj = {'rest': R_obj, 'standing': R, 'lying': lying,
                         'upside_down': scene._rot(np.array([1.0, 0.0, 0.0]), 180.0) @ R}[pose]
                turn = rng.uniform(-90.0, 90.0)
                R_obj = scene._rot(np.array([0.0, 0.0, 1.0]), turn) @ R_obj
                pose = f'{pose} {turn:.0f}deg'
            elif self.table_pose == 'edge' and name == 'pen':
                pose = 'edge'  # along the table edge, 1 cm from it: a finger fits below
                R_obj = np.column_stack([[0, 0, 1], [0, -1, 0], [1, 0, 0]])
                palm[1] = -(scene.TABLE['half'][1] - 0.01)
            place = (np.r_[palm[:2], -scene.lowest_z(name, R_obj) + 0.001], R_obj)
        away = np.r_[np.asarray(scene.PERSON_XY) - palm[:2], 0.0]
        far = palm + 0.40 * away / np.linalg.norm(away) - [0.0, 0.0, 0.05]
        if offer is not None and 'stand' in offer:
            # 2/12, 13:40: with the standing person the hand rests where a relaxed person holds the object before and after giving it:
            # in front of the waist on the offering side (32 cm ahead, 17 cm out, at the elbow's height); 40 cm towards PERSON_XY fell inside the
            # chest of the person now standing at the table (a long object then went into the torso and the hand was pushed out in a jump)
            st, fc = np.asarray(offer['stand'], float), np.r_[np.asarray(offer['facing'], float), 0.0]
            lat = np.cross([0.0, 0.0, 1.0], fc) * (1.0 if offer.get('side', 'r') == 'l' else -1.0)
            far = np.r_[st, scene.FLOOR_Z] + 0.32 * fc + 0.17 * lat + np.array([0.0, 0.0, 1.2])   # the forearm level, the elbow ~90 deg
        self.trial = {'n': len(self.results) + 1, 'object': name, 'palm': o['palm'], 'give': palm.round(3).tolist(),
                      'offer': (offer or {}).get('mode', 'natural'), 'hand_side': (offer or {}).get('side', 'r'),
                      'yaw_deg': round(yaw, 1), 'tilt_deg': round(tilt, 1), 'pose': pose, 'grasps': 0, 'd405_detections': 0, 'reoffers': 0,
                      'aborts': [], 'phases': [], 'returns': 0, 'tcp_path_m': 0.0, 'tcp_rot_deg': 0.0,
                      'clearance_cm': None, 't0': self.now(), 'far': far, 'R': R, 'place': place}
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
            if len(self.ready) == len(READY) and self.mode == 'present':
                self.get_logger().info('pipeline ready: objects shown to the D405, robot still')
                self.present_next(t)
            elif len(self.ready) == len(READY) and (self.oracle or os.environ.get('GRASP_SIM_PERSON', 'kuka') == 'kuka'):
                # no HGGD to warm up (oracle), or 2/12 the standing person: the warm-up point (WARM_PALM, 0.3 m under the D405 at the
                # start pose) is 60 cm ahead of the chest and 12 cm over the table, out of a real arm's reach: the object never came
                # under the D405 and the warm-up waited its 90 s timeout. The first trial warms the grasp node up
                self.get_logger().info('pipeline ready, ' + ('ideal grasps (grasps:=oracle)' if self.oracle else 'no warm-up (standing person)'))
                self.new_trial()
                self.hand, self.counted = (self.trial['far'], self.trial['R']), self.trial['object']
                self.set_state('AWAY')
            elif len(self.ready) == len(READY):
                name = self.plan[0]
                self.get_logger().info(f'pipeline ready, HGGD warm-up with the {name} under the D405')
                self.new_trial()
                tr = self.trial
                self.trial, self.held = None, name
                self.hand = (tr['far'], tr['R'])
                warm = np.array(WARM_PALM)
                self.motion = (t, WARM_S, tr['far'], warm, scene.hand_rotation(scene.OBJECTS[name]['palm'], warm))
                self.warm_trial = tr
                self.set_state('WARMUP')
            elif time.monotonic() - self.wait_logged > 10.0:
                self.wait_logged = time.monotonic()
                self.get_logger().info(f'waiting for: {", ".join(k for k in READY if k not in self.ready)}')
            return

        tr, elapsed = self.trial, t - self.state_t
        if self.state == 'PRESENT' and elapsed >= PRESENT_MOVE_S + PRESENT_HOLD_S:
            self.present_next(t)
        if self.state == 'WARMUP' and elapsed > WARM_S and (self.grasps or elapsed > WARM_TIMEOUT_S):
            self.get_logger().info(f'HGGD warm-up: {self.grasps} grasp poses in {elapsed - WARM_S:.0f} s')
            self.motion = (t, WARM_S, self.hand[0], self.warm_trial['far'], self.hand[1])
            self.set_state('WARMBACK')
        elif self.state == 'WARMBACK' and elapsed > WARM_S:
            self.held, self.trial = '', self.warm_trial
            self.counted = self.trial['object']
            self.trial['t0'] = t
            self.motion = (t, AWAY_S, self.hand[0], self.trial['far'], self.trial['R'])  # turned for the trial
            self.set_state('AWAY')
        stuck = self.state == 'AWAY' and elapsed > STUCK_S and self.phase != 'HOME'
        if stuck and not tr.get('stuck'):  # the next object goes ahead: its grasps replace the stale one
            self.get_logger().error(f'executor still in {self.phase} {STUCK_S:.0f} s after the trial: next trial anyway')
            tr['stuck'] = self.phase
            self.arm_home_pub.publish(Empty())  # 10/11: arm jammed, put back at the start pose (trial marked 'stuck')
        if (self.state == 'AWAY' and elapsed >= AWAY_S and t - self.motion[0] >= self.motion[1]
                and (self.phase == 'HOME' or stuck) and (self.arm_at_home(elapsed) or stuck)):
            self.held = tr['object']
            if tr.get('place') is not None:  # table: the object already at rest there when the hand "comes"
                self.park_pub.publish(Empty())
                p_obj, R_obj = tr['place']
                msg = PoseStamped()
                msg.header.frame_id = tr['object']
                msg.pose.position = Point(x=float(p_obj[0]), y=float(p_obj[1]), z=float(p_obj[2]))
                q = scene.matrix_quat(R_obj)
                (msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y,
                 msg.pose.orientation.z) = map(float, q)
                self.place_pub.publish(msg)
            if getattr(self, '_pending_offer', None) is not None:   # GRASP_SIM_OFFER_AT_TAKE: now the person switches hands
                self.offer_pub.publish(self._pending_offer)
                self._pending_offer = None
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
            # 10/12/2026: the brain waits for a new command after the gripper is re-armed (lab: the operator says "Kuka, grasp" once it
            # is armed). The person's 'grasp' at the offer came 1-3 s BEFORE the re-arm of the previous grasp and was lost: half the
            # offers ended "no grasp in 25 s" (vis10, 9/12 val9b). With the robot at HOME in front of the offer, the person says it
            # again every CMD_REPEAT_S, as the operator does
            if self.cmd_pub is not None and self.phase == 'HOME' and t - getattr(self, '_last_cmd_t', -1e9) >= CMD_REPEAT_S:
                self._say_grasp()
            if self.drift_m > 0.0 and self.phase == 'APPROACH' and not tr.get('drift'):
                a = self.rng.uniform(0.0, 2.0 * np.pi)
                d = self.drift_m * np.array([np.cos(a), np.sin(a), self.rng.uniform(-0.3, 0.3)])
                tr['drift'] = [round(float(v), 3) for v in d]
                tr['give'] = list(np.asarray(tr['give']) + d)
                self.move(np.array(tr['give']), DRIFT_S)
            if self.phase == 'HOME' and t - max(self.phase_t, self.state_t) >= REOFFER_S:
                back = np.asarray(tr['far']) - tr['give']
                self.move(tr['give'] + BACK_M * back / np.linalg.norm(back), BACK_S)
                tr['reoffers'] += 1
                self.set_state('BACK')
            elif self.phase == 'HOLD' or (self.phase == 'CLOSE' and RELEASE_ON_CLOSE_S > 0.0 and t - self.phase_t >= RELEASE_ON_CLOSE_S):
                # 10/12/2026 (the user: "held by the handle, it has to rip it out of my hand: close, then give me the time to take the
                # fingers off the handle"): the person lets go once the gripper has been closing RELEASE_ON_CLOSE_S, before the lift
                tcp, obj = self.pose('fr3_hand_tcp'), self.pose('grasp_sim_object')
                tr['letgo'] = None if tcp is None or obj is None else tcp[1].T @ (obj[0] - tcp[0])
                self.held = ''
                self.set_state('LETGO')
            elif t - tr['give_t'] > (min(GIVE_TIMEOUT_S, self.replay_wins[(tr['n'] - 1) % len(self.replay_wins)][0][-1] + REPLAY_PATIENCE_S)
                                     if getattr(self, 'replay_wins', None) else GIVE_TIMEOUT_S):  # 12/11: the window's length, as the KUKA replay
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
                if tr.get('letgo') is None or tcp is None or obj is None:
                    self.finish(False, 'no TF')
                else:
                    slip = float(np.linalg.norm(tcp[1].T @ (obj[0] - tcp[0]) - tr['letgo']))
                    tr['slip_cm'] = round(100 * slip, 1)
                    empty = tr.get('width_mm', 0.0) < 1000 * EMPTY_WIDTH_M
                    self.finish(slip < SLIP_M and not empty,
                                'gripper closed empty' if empty else 'dropped' if slip >= SLIP_M else '')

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
                if self.replay_abs is not None:
                    p = self.abs_at(t)[0]
                    if getattr(self, 'replay_absolute', False):
                        R = self.replay_R
                    p = p + self.perturb_at(t)
                elif self.replay is not None:
                    p = p + self.replay_at(t)[0]
                else:
                    p = p + (self.bank_at(t)[0] if NOISE_BANK else self.sway_at(t))
            self.hand = (p, R)
        if self.hand is not None:
            p, R = self.hand
            table = (self.mode == 'table' and tr is not None and tr.get('place') is not None
                     and self.state in ('TAKE', 'COME', 'GIVE', 'BACK', 'LETGO'))
            if table:
                p = np.array(TABLE_HAND_PARK)
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), 'base'
            msg.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            q = scene.matrix_quat(R)
            msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(
                float, q)
            self.hand_pub.publish(msg)
            ha = self.hand_actual
            if ha is not None and t - ha[0] < 0.1 and not table:   # the physical hand of the world, when it reports it
                self.history.append((t, ha[1].copy(), ha[2], self.held))  # perceived
            else:
                self.history.append((t, self.hand[0].copy(), R, self.held))  # perceived
        self.held_pub.publish(String(data='' if self.hand is not None and table else self.held))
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
        d = min(segment_distance(a0, a1, p + R @ b0, p + R @ b1) - 0.010 - r
                for a0, a1 in pads for b0, b1, r in bones)
        tr['clearance_cm'] = round(100 * d, 1) if tr['clearance_cm'] is None else min(tr['clearance_cm'], round(100 * d, 1))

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

    def on_hand_force(self, msg):
        tr = getattr(self, 'trial', None)
        if tr is not None and msg.data:
            tr['hand_force_max_n'] = round(max(tr.get('hand_force_max_n', 0.0), float(msg.data[0])), 2)

    def finish(self, success, why):
        tr = self.trial
        tr.update(success=bool(success), outcome='ok' if success else why)
        if not success and tr['aborts']:
            tr['outcome'] += ' (aborts: ' + '; '.join(dict.fromkeys(tr['aborts'])) + ')'
        self.get_logger().info(f'trial {tr["n"]} {tr["object"]}: {"SUCCESS" if success else "FAIL " + tr["outcome"]}'
                               f', CLOSE after {tr.get("close_s")} s, clearance {tr["clearance_cm"]} cm, hand force {tr.get("hand_force_max_n", "-")} N, '
                               f'grasps {tr["grasps"]}')
        row = {k: v for k, v in tr.items() if k not in ('far', 'R', 't0', 'give_t', 'arrive_t', 'letgo', 'place', 'drop')}
        self.results.append(row)
        with open(os.path.join(self.out_dir, 'trials.jsonl'), 'a', encoding='utf-8') as file:
            file.write(json.dumps(row) + '\n')
        self.held = ''
        if len(self.results) == len(self.plan):
            self.move(tr['far'], COME_S)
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

    def present_next(self, t):
        """Next pose under the D405 (start pose: TCP 0.32, 0, 0.46 looking down), slowly; the end after the last."""
        done = getattr(self, 'presented', 0) if self.grasps else 0  # HGGD warm-up (~10 s): not counted
        if not self.grasps:
            self.per_object = {o: dict.fromkeys(c, 0) for o, c in self.per_object.items()}
            self.drift = {o: {b: [] for b in DRIFT_AGES} for o in self.drift}
        if done == len(self.plan):
            self.summary()
            raise SystemExit
        ordered = sorted(self.plan, key=list(dict.fromkeys(self.plan)).index)  # one object at a time
        name, self.presented = ordered[done], done + 1
        palm = np.array([self.rng.uniform(0.28, 0.42), self.rng.uniform(-0.12, 0.05), self.rng.uniform(0.05, 0.20)])
        R = scene.hand_rotation(scene.OBJECTS[name]['palm'], palm, self.rng.uniform(-30, 30), self.rng.uniform(-15, 15))
        if self.hand is None:
            self.hand = (palm + [0.3, -0.4, 0.0], R)
        if name != self.held:
            self.get_logger().info(f'showing the {name} to the D405')
        self.held, self.counted = name, name
        self.motion = (t, PRESENT_MOVE_S, self.hand[0].copy(), palm, R)
        self.set_state('PRESENT')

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
        lines += ['', 'grasp pose node  HGGD runs  published  near hand  palm side  collision  off object  '
                  'HGGD grasps, pads on the object', '-' * 104]
        for name, c in self.per_object.items():
            share = lambda k: f'{c[k]} ({100 * c[k] / c["d405"]:.0f}%)' if c['d405'] else str(c[k])
            lines.append(f'{name:<16} {c["d405"]:>9}  {share("published"):>9}  {share("near hand"):>9}  '
                         f'{share("palm side"):>9}  {share("collision"):>9}  {share("off object"):>10}  '
                         + (f'{c["on object"]}/{c["hggd grasps"]} ({100 * c["on object"] / c["hggd grasps"]:.0f}%)'
                            if c['hggd grasps'] else '-'))
        lines += ['', 'republished grasps, drift on the object [mm] median / p90 (n), by age since the HGGD frame',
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
