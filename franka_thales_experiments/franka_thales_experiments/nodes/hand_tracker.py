#!/usr/bin/env python3
"""Hand tracker: RGB-D image -> landmarks 0, 5, 9, 17 of the ACTIVE hand -> HandTrackingRaw.

Stage 1 (camera callback): hand detector, RTMW (GPU) or MediaPipe Holistic (fallback).
Stage 2 (worker thread, overlapped with the next stage 1): ACTIVE hand (HandSelector),
landmarks = mean of RTMW and the hand model on the hand crop (model_landmarks), 3D from the
aligned depth, palm plane, publishing.
When the ACTIVE hand is not seen: gripper camera (D405), then the arm bridge (pose
wrist + elbow, up to arm_bridge_s), then NO_HAND.
"""

import queue
import threading
import os
import time
from collections import deque
from types import SimpleNamespace

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from franka_thales_experiments.utils import quiet_shutdown
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from franka_thales_msgs.msg import HandObjectState, HandTrackingRaw
from geometry_msgs.msg import Point, Vector3
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from franka_thales_experiments.utils.active_hand_selector import HandSelector
from franka_thales_experiments.utils import hand_gesture
from franka_thales_experiments.utils.camera_yaml import load_camera_info_yaml
from franka_thales_experiments.utils.hand_detectors import (GripperCamera, MediapipeHandDetector, palm_chirality,
                                                     signed_palm_normal)
from franka_thales_experiments.utils.math_utils import unit
from franka_thales_experiments.utils.hand_kalman_stage import KalmanStage
from franka_thales_experiments.utils.hand_state_stage import HandStateStage

RAW = HandTrackingRaw


def draw_status(image, text):
    if image is not None:
        cv2.putText(image, text, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 1)


def palm_region_depth(depth_image, poly_px, scale, erode_px=3, band_m=0.04, min_px=30):
    """Median depth [m] of the pixels inside the palm polygon (wrist + MCPs, image pixels), eroded by erode_px, after dropping the
    pixels farther than band_m from the first median (background through the fingers, the table, the sleeve). None with < min_px."""
    h, w = depth_image.shape[:2]
    x0, y0 = np.floor(poly_px.min(0)).astype(int) - 1
    x1, y1 = np.ceil(poly_px.max(0)).astype(int) + 2
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return None
    m = np.zeros((y1 - y0, x1 - x0), np.uint8)
    hull = cv2.convexHull((poly_px - [x0, y0]).astype(np.int32))
    cv2.fillConvexPoly(m, hull, 1)
    if erode_px > 0:
        m = cv2.erode(m, np.ones((2 * erode_px + 1, 2 * erode_px + 1), np.uint8))
    z = depth_image[y0:y1, x0:x1][m > 0].astype(np.float64) * scale
    z = z[np.isfinite(z) & (z >= 0.10) & (z <= 3.0)]
    if z.size < min_px:
        return None
    z0 = float(np.median(z))
    z = z[np.abs(z - z0) <= band_m]
    return float(np.median(z)) if z.size >= min_px else None


class HumanHandTracker(Node):

    LANDMARK_IDS = (0, 5, 9, 17)
    GEOMETRY_LANDMARK_IDS = (0, 5, 9, 13, 17)  # palm plane only, not in HandTrackingRaw
    POSE_ARM = {RAW.HAND_LEFT: (15, 13), RAW.HAND_RIGHT: (16, 14)}  # pose wrist, elbow

    def __init__(self):
        super().__init__('hand_tracker')
        self.param = lambda name: self.declare_parameter(  # config/hand_tracking.yaml, passed by the launch
            name, descriptor=ParameterDescriptor(dynamic_typing=True)).value
        config_dir = get_package_share_directory('franka_thales_experiments') + '/config/'

        # ---- camera model
        intrinsics = load_camera_info_yaml(config_dir + 'camera_intrinsics.yaml')
        if intrinsics is None:
            raise RuntimeError('camera_intrinsics.yaml not valid')
        k = intrinsics['k']
        self.fx, self.fy, self.cx, self.cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])

        with open(config_dir + 'camera_extrinsics.yaml', 'r', encoding='utf-8') as file:
            extrinsics = yaml.safe_load(file)
        self.target_frame, self.camera_frame = extrinsics['parent_frame'], extrinsics['child_frame']
        t, q = extrinsics['translation'], extrinsics['rotation']
        self.camera_translation = np.array([t['x'], t['y'], t['z']], dtype=float)
        self.camera_rotation = Rotation.from_quat([q['x'], q['y'], q['z'], q['w']]).as_matrix()

        # ---- hand detector: RTMW, MediaPipe Holistic if RTMW is not available
        self.publish_debug = bool(self.param('publish_debug_image'))
        # 17/11 (Alienware: tracker 35 Hz with a hand, the hand model up to 3 times a frame): the gestures with the hand model only when
        # something uses them (lab_voice GESTURES=1 -> gesture_hand_model:=true); off, they come from the RTMW keypoints alone (the
        # /handover/gesture topic is still published). The ACTIVE hand keeps its hand model for the palm
        ghm = self.param('gesture_hand_model')
        self.gesture_hand_model = True if ghm is None else bool(ghm)
        self.show_selected_landmarks = bool(self.param('show_selected_landmarks'))
        self.detector_name = str(self.param('hand_detector'))
        self.detector = None
        if self.detector_name == 'rtmw':
            mode = str(self.param('rtmw_mode'))
            if mode not in ('lightweight', 'balanced'):
                self.get_logger().warn(f'rtmw_mode {mode} not supported (lightweight | balanced): lightweight')
                mode = 'lightweight'
            try:
                from franka_thales_experiments.utils.hand_detectors import RtmwHandDetector
                self.detector = RtmwHandDetector(
                    mode=mode, tensorrt=bool(self.param('rtmw_tensorrt')),
                    hand_model=bool(self.param('palm_hand_model')),
                    to_base=lambda u, v, z: self.apply_transform(
                        np.array([(u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z])))
                self.get_logger().info(f'RTMW {mode}: {self.detector.engine}')
            except Exception as error:  # no GPU / rtmlib: keep the tracker running
                self.get_logger().warn(f'RTMW unavailable ({error}): hand_detector=mediapipe')
                self.detector_name = 'mediapipe'
        if self.detector is None:
            complexity = int(self.param('model_complexity'))
            if complexity not in (0, 1):
                raise ValueError('model_complexity must be 0 or 1')
            self.detector = MediapipeHandDetector(
                bool(self.param('static_image_mode')), complexity,
                float(self.param('min_detection_confidence')), float(self.param('min_tracking_confidence')))

        self.palm_normal_method = str(self.param('palm_normal_method'))
        # 13/11 (run 165832: the raw palm (mean of 0/5/9/17, each a 5x5 depth patch) jittered 65 mm in depth, std, at 1.5 m from the D455: the
        # patches of wrist and knuckles sit at the hand's edge and take background pixels; the Kalman brings it to 11 mm, with lag). The
        # depth common to the palm landmarks from the whole palm surface: the pixels inside wrist + MCP 5/9/13/17, eroded, background
        # rejected (+-4 cm around their median); each landmark keeps its own relative depth within +-3 cm. The palm plane is computed apart
        v = self.param('palm_depth_region')
        self.palm_depth_region = True if v is None else bool(v)
        if self.detector_name == 'rtmw' and self.palm_normal_method == 'mediapipe':
            self.palm_normal_method = 'depth'  # RTMW hands have no z
        self.palm_chirality_min = float(self.param('palm_chirality_min'))
        self.palm_down_chirality = float(self.param('palm_down_chirality'))
        self._chirality = {}  # side -> (average, stamp)
        self.arm_bridge_s = float(self.param('arm_bridge_s'))
        self.get_logger().info(
            f'hand_detector={self.detector_name}, palm_normal_method={self.palm_normal_method}')

        # ---- ACTIVE hand selector and gripper camera (both need the robot TF)
        self.selector = HandSelector(self, config_dir + 'fr3_complete.yaml', self.target_frame, self.param)
        self.gripper = None
        self._last_active = None  # (t, side, palm in base) of the last measured ACTIVE hand
        self._gripper_offsets = deque(maxlen=30)  # (t, main - gripper camera palm) with both cameras on the hand
        self._arm_anchor = None
        if bool(self.param('gripper_camera')):
            self.gripper = GripperCamera(
                self, os.environ.get('FR3_D405_EXTRINSICS') or config_dir + 'd405_extrinsics.yaml',
                lambda link, stamp: self.selector.tf.lookup_best_effort([link], stamp).get(link),
                str(self.param('gripper_camera_namespace')),
                debug=self.publish_debug,
                target=lambda: (None if self._last_active is None
                                else (self._last_active[0], self._last_active[2])))

        # ---- ROS I/O: newest frame only (no backlog latency), two overlapped stages
        self.bridge = CvBridge()
        self.tracking_publisher = self.create_publisher(HandTrackingRaw, '/handover/hand_tracking_raw', 10)
        # the Kalman filter and the hand state run in this node, called on each published frame (no DDS hops, no extra
        # processes); /handover/hand_tracking_filtered and /handover/hand_state are published as before
        # 28/11: the hand - gripper distance and its observer (nodes/hand_distance.py) as the stage after the hand state, in this
        # frame thread: no process, timer or thread of its own (as a node apart it took 0.2 core; as a second node in this process,
        # with its 100 Hz timer, it slowed the tracker from 49 to 40 Hz). Checked on the whole 19/11 replay against the node alone:
        # 20916 messages, distance p95 1.6 mm apart, observer state the same in 99.9 %, the tracker still 48.8 Hz
        from franka_thales_experiments.nodes.hand_distance import HandoverDistanceEstimator
        self.distance_stage = HandoverDistanceEstimator(stage_clock=self.get_clock())
        self.state_stage = HandStateStage(self, next_stage=self.distance_stage)
        self.kalman_stage = KalmanStage(self, next_stage=self.state_stage)
        self.create_subscription(HandObjectState, '/handover/hand_object', self.selector.object_callback, 10)
        self.debug_image_publisher = self.create_publisher(Image, '/handover/hand_debug_image_raw', 10)
        # 11/11: the hand named by voice (left | right | auto) and the fist / open gesture of both hands, per frame
        # ("active=fist standby=none"; voice_commands turns it into commands when gesture_commands is on)
        self.create_subscription(String, '/handover/hand_request', self.on_hand_request, 10)
        self.wrong_hand_pub = self.create_publisher(String, '/handover/wrong_hand', 10)
        # 27/11: the gesture's reference point (handover_manager) drawn on the debug image with the palm
        from geometry_msgs.msg import PointStamped
        self._gesture_ref = None
        # 27/11 "Franka, inspect there": the pointed spot, once, on the command (inspect_target); handover_manager goes over it
        self._inspect_pending = None
        self.inspect_pub = self.create_publisher(String, '/handover/inspect_target', 5)
        self.create_subscription(String, '/handover/command', lambda m: setattr(
            self, '_inspect_pending', time.monotonic() if m.data.strip().lower() == 'inspect' else self._inspect_pending), 10)
        self.create_subscription(PointStamped, '/handover/gesture_reference',
                                 lambda m: setattr(self, '_gesture_ref', (time.monotonic(), np.array([m.point.x, m.point.y, m.point.z]))), 5)   # 25/11: 'left' / 'right' = the hand held out
        self.gesture_publisher = self.create_publisher(String, '/handover/gesture', 10)
        # 17/11: "Franka, gestures" / "Franka, no gestures" (voice_commands): the hand model for the gestures on / off at run time
        from rclpy.qos import DurabilityPolicy
        from std_msgs.msg import Bool
        self.create_subscription(Bool, '/handover/gesture_mode', self.on_gesture_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.synchronizer = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, '/camera/camera/color/image_raw', qos_profile=image_qos),
             Subscriber(self, Image, '/camera/camera/aligned_depth_to_color/image_raw', qos_profile=image_qos)],
            queue_size=2, slop=0.05)
        self.create_subscription(CameraInfo, '/camera/camera/aligned_depth_to_color/camera_info',
                                 self.color_info_callback, qos_profile_sensor_data)

        self._frames = queue.Queue(maxsize=1)  # stage 2 one frame behind at most
        self._timing = {'stage1': [], 'stage2': [], 'stamps': []}
        self._stopping = threading.Event()
        self._worker = threading.Thread(target=self._frame_worker, daemon=True)
        self._worker.start()
        self.synchronizer.registerCallback(self.image_callback)

        self.get_logger().info(f'Human hand tracker: {self.camera_frame} -> {self.target_frame}')

    def color_info_callback(self, msg):
        if msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self.fx, self.fy = float(msg.k[0]), float(msg.k[4])
            self.cx, self.cy = float(msg.k[2]), float(msg.k[5])

    # ------------------------------------------------------------ RGB-D geometry
    def palm_depth_from_region(self, hand, points, shape, depth_image, encoding):
        """The palm landmarks moved along their rays to the palm surface depth (see palm_depth_region)."""
        h, w = shape[:2]
        poly = np.array([[np.clip(hand[i].x * (w - 1), 0, w - 1), np.clip(hand[i].y * (h - 1), 0, h - 1)]
                         for i in self.GEOMETRY_LANDMARK_IDS], np.float32)
        z_r = palm_region_depth(depth_image, poly, 0.001 if (encoding in ('16UC1', 'mono16') or depth_image.dtype == np.uint16) else 1.0)
        if z_r is None:
            return points
        own = [p[2] for p in points.values() if p is not None]
        ref = float(np.median(own)) if own else z_r
        out = {}
        for i, p in points.items():
            if p is None:
                out[i] = None  # as before: landmarks_3d fills a missing one from the others
                continue
            z = z_r + float(np.clip(p[2] - ref, -0.03, 0.03))
            out[i] = p * (z / p[2])
        return out

    INSPECT_ROBOT_CYL_R = 0.20   # 14/12/2026: depth points this close to the base's axis (the robot) left out of the inspect search
    INSPECT_ROBOT_R = 0.15   # 14/12/2026: no inspect target this close to the robot base's axis (horizontally)
    INSPECT_REACH_M = 0.20   # the pointed object within this of the fingertip (the user)

    def _inspect_step(self, hand, shape, depth_image, encoding, result, image=None):
        """27/11 "Franka, inspect there" (one frame of the ACTIVE hand): the pointed spot from its index (14/12/2026: out of the frame
        loop, with the reasons of a failure counted for the log)."""
        cam = [None if lm.visibility <= 0.3 else self.landmark_to_3d(lm, shape, depth_image, encoding) for lm in hand]
        z = np.median([p[2] for p in cam if p is not None]) if any(p is not None for p in cam) else None
        hand_points = [np.full(3, np.nan) if p is None
                       else self.apply_transform(p if abs(p[2] - z) <= 0.10 else p * z / p[2]) for p in cam]
        if self._inspect_pending is not None:
            now_m = time.monotonic()
            if now_m - self._inspect_pending > 4.0:
                # 14/12/2026 (lab 11:50 and 11:51: two 'no steady pointing' on an object on the table): why, for the next look
                why = getattr(self, '_inspect_why', {})
                T_ = np.array([x[1] for x in getattr(self, '_inspect_seen', [])]) if getattr(self, '_inspect_seen', []) else np.zeros((0, 3))
                spread = (f', the last second\'s targets {len(T_)} spread {100 * float(np.median(np.linalg.norm(T_ - np.median(T_, axis=0), axis=1))):.0f} cm'
                          if len(T_) else '')
                self._inspect_pending, self._inspect_seen, self._inspect_why = None, [], {}
                self.get_logger().info(f'inspect: no steady pointing in 4 s (frames: {why or "none with the active hand"}{spread})')
            else:
                # the target once the finger points steadily (5 estimates within 3 cm in 0.6 s): not the hand still being raised
                # 27/11 lab 174108: the pointing fingertip had no depth in 236 of 238 frames: for inspect, an index keypoint without
                # depth is its 2D point at the hand's median depth
                hp = [np.asarray(q, float) for q in hand_points]
                hp_measured = [bool(np.isfinite(q).all()) for q in hp]
                if z is not None:
                    for k in (5, 6, 7, 8):
                        if not np.isfinite(hp[k]).all() and hand[k].visibility > 0.1:
                            h_, w_ = shape[:2]
                            u, v = hand[k].x * (w_ - 1), hand[k].y * (h_ - 1)
                            hp[k] = self.apply_transform(np.array([(u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z]))
                # the measured fingertip, else the measured joint before it (lab 174108, the first try: the tip measured in 2 of 238
                # frames, joint 7 in 174), else the 2D estimates above
                tip_k = 8 if hp_measured[8] else 7 if hp_measured[7] else 8
                from franka_thales_experiments.follow.gesture import parse_body
                b_ = parse_body(self.body_axes(result.pose_landmarks, shape, depth_image, encoding))
                found = self.inspect_target(hp, depth_image, encoding, tip_k=tip_k, head=b_[2] if b_ is not None else None)
                # 14/12/2026 (lab: 'no steady pointing' / the blue ball not found; scripts/inspect_replay.py on the 17 lab inspects
                # 30/11-14/12 with the live 5-vote): the eye -> fingertip ray of 27/11 goes steeply past an object pointed at from close
                # by (the fingertip 14 cm over the cart): when it finds NOTHING, the finger's own axis (knuckle -> tip) is tried; the
                # inspects of 30/11-10/12 unchanged, 14/12: 11:50 / 12:04 found (before: nothing), 12:27 the blue ball. Never a target
                # within INSPECT_ROBOT_R of the base's axis (1/12 18:03: the finger axis' 'object' was the robot's base)
                if found is not None and float(np.hypot(found[0][0], found[0][1])) < self.INSPECT_ROBOT_R:
                    found = None
                if found is None:
                    alt = self.inspect_target(hp, depth_image, encoding, tip_k=tip_k, head=None)
                    if alt is not None and 'object' in alt[2] and float(np.hypot(alt[0][0], alt[0][1])) >= self.INSPECT_ROBOT_R:
                        found = (alt[0], alt[1], alt[2] + ' (the finger axis)')
                if found is not None and float(np.hypot(found[0][0], found[0][1])) < self.INSPECT_ROBOT_R:
                    found = None
                w_ = getattr(self, '_inspect_why', {})
                k_ = ('no index knuckle/tip' if not (np.isfinite(hp[5]).all() and np.isfinite(hp[tip_k]).all()) else
                      'no target' if found is None else 'target')
                w_[k_] = w_.get(k_, 0) + 1
                self._inspect_why = w_
                seen = [x for x in getattr(self, '_inspect_seen', []) if now_m - x[0] <= 1.0] + ([(now_m, *found)] if found else [])
                self._inspect_seen = seen
                T = np.array([x[1] for x in seen]) if seen else np.zeros((0, 3))
                # a vote (lab 174832: the estimates scattered 10-15 cm by a few noisy ones): the estimates of the last second within
                # 5 cm of their median; 5 of them make the target, their median
                agree = np.linalg.norm(T - np.median(T, axis=0), axis=1) <= 0.05 if len(T) else np.zeros(0, bool)
                if agree.sum() >= 5:
                    self._inspect_pending, self._inspect_seen = None, []
                    t, tip, how = np.median(T[agree], axis=0), seen[-1][2], seen[-1][3]
                    self.inspect_pub.publish(String(data='target=%.4f,%.4f,%.4f tip=%.4f,%.4f,%.4f' % (*t, *tip)))
                    self.get_logger().info(f'inspect: {how}, target {np.round(100 * t, 1).tolist()} cm')

    def inspect_target(self, hand_points, depth_image, encoding, tip_k=8, head=None):
        """27/11 (the user: "inspect there, I point with the index finger; the object is within 20 cm of my finger; favour
        something on the table over the flat table"): (target, fingertip, how) in the base frame, or None. The index ray
        (knuckle 5 -> tip 8); the D455 depth (every 4th pixel) in the base frame, the person's hand left out (6 cm of its
        points); the first depth point within 2 cm of the ray up to 20 cm (+5) past the tip, else the point 20 cm along it;
        around it (8 cm, not over it by more than 5 cm) the table's height (20th percentile) and, 2.5 cm over it, an object:
        its middle and top (95th percentile), else the hit, else the table under the point."""
        try:
            H = np.array([np.asarray(p, float) for p in hand_points])
            knuckle, tip = H[5], H[tip_k]
            if not (np.isfinite(knuckle).all() and np.isfinite(tip).all()):
                return None
            d = tip - knuckle
            if float(np.linalg.norm(d)) < 0.02:
                return None
            # 27/11 lab 180458: people point along the eye -> fingertip line, not the finger's own axis (the knuckle -> tip ray passed
            # beside the banana): with the nose seen, the ray from it through the fingertip
            if head is not None and np.isfinite(head).all() and float(np.linalg.norm(tip - head)) > 0.2:
                d = tip - np.asarray(head, float)
            d /= np.linalg.norm(d)
            # 14/12/2026 (lab 13:09: the blue ball pointed at, 6 cm, ~1.6 m from the D455: 8 points at every 4th pixel, under the 20 an
            # object needs, and the table around it with holes: nothing found): every 2nd pixel (4x the points)
            D = depth_image[::2, ::2].astype(float) * (1e-3 if encoding in ('16UC1', 'mono16') or depth_image.dtype == np.uint16 else 1.0)
            vv, uu = np.mgrid[0:depth_image.shape[0]:2, 0:depth_image.shape[1]:2]
            ok = (D > 0.1) & (D < 3.0)
            cam = np.stack([(uu[ok] - self.cx) * D[ok] / self.fx, (vv[ok] - self.cy) * D[ok] / self.fy, D[ok]], axis=1)
            P = cam @ self.camera_rotation.T + self.camera_translation
            # 14/12/2026: the robot itself (its base and column, within INSPECT_ROBOT_CYL_R of the base's axis) is never the object:
            # with every 2nd pixel its base became 'the object nearest the ray' in 4 of the 17 lab inspects
            P = P[np.hypot(P[:, 0], P[:, 1]) > self.INSPECT_ROBOT_CYL_R]
            Hf = H[np.isfinite(H).all(axis=1)]
            # 27/11 lab 174832 (the banana 3-4 cm under the fingertip): only the finger's own thickness left out, not 6 cm around it
            P = P[np.min(np.linalg.norm(P[:, None, :] - Hf[None, :, :], axis=2), axis=1) > 0.025]
            rel = P - tip
            s = rel @ d
            on = (s > 0.03) & (s < self.INSPECT_REACH_M + 0.05) & (np.linalg.norm(rel - np.outer(s, d), axis=1) < 0.02)
            hit = P[on][np.argmin(s[on])] if on.any() else None
            cand = hit if hit is not None else tip + self.INSPECT_REACH_M * d
            # 27/11 lab 174108 (the banana pointed at, the gripper a bit off): the object nearest the ray's axis anywhere 5-45 cm along
            # it (a cone 4 cm + 15 % of the distance), over the table under the ray (20th percentile of the points below it)
            O = None
            below = (np.linalg.norm((P - tip)[:, :2], axis=1) < 0.50) & (P[:, 2] < tip[2]) & (P[:, 2] > tip[2] - 0.60)
            if below.sum() >= 50:
                # the table: the most populated 1 cm height under the finger (lab 180458: the 20th percentile took the cabinet's front
                # face, the table's top itself became the 'object', the target fell on its edge in front of the banana)
                zb = P[below, 2]
                h, e = np.histogram(zb, bins=np.arange(zb.min(), zb.max() + 0.02, 0.01))
                k = int(np.argmax(h))
                ztab = float(np.median(zb[(zb >= e[k] - 0.01) & (zb <= e[k + 1] + 0.01)]))
                perp = np.linalg.norm(rel - np.outer(s, d), axis=1)
                # 27/11 lab 180458: only what is under the hand (5 cm over the fingertip at most: the robot's arm was taken once)
                low = (P[:, 2] > ztab + 0.015) & (P[:, 2] < tip[2] + 0.05)
                cone = (s > 0.0) & (s < 0.45) & (perp < 0.04 + 0.20 * s) & low & (P[:, 2] > ztab + 0.025)
                if cone.sum() >= 20:
                    # the whole object: the region grown from the point nearest the ray through neighbouring 1.5 cm voxels of points
                    # over the table (lab 180458: a 6 cm disc around that point fell on one end of the banana); its centre and top
                    seed = P[cone][np.argmin(perp[cone])]
                    Q = P[low & (np.linalg.norm((P - seed)[:, :2], axis=1) < 0.30)]
                    vox = np.floor(Q / 0.015).astype(int)
                    keys = {tuple(v) for v in vox}
                    start = tuple(np.floor(seed / 0.015).astype(int))
                    grown, todo = {start}, [start]
                    while todo and len(grown) < 4000:
                        x0, y0, z0 = todo.pop()
                        for dx in (-1, 0, 1):
                            for dy in (-1, 0, 1):
                                for dz in (-1, 0, 1):
                                    k = (x0 + dx, y0 + dy, z0 + dz)
                                    if k in keys and k not in grown:
                                        grown.add(k)
                                        todo.append(k)
                    inside = np.array([tuple(v) in grown for v in vox])
                    O = Q[inside] if inside.sum() >= 20 else None
                    c = seed
            if O is not None:
                return (np.array([np.median(O[:, 0]), np.median(O[:, 1]), np.percentile(O[:, 2], 95)]), tip,
                        f'the object nearest the ray ({len(O)} points, {100 * float(c @ d - tip @ d):.0f} cm along it)')
            # never the floor (lab 174832: a 'table' at -104 cm): not more than 40 cm under the fingertip
            near = (np.linalg.norm((P - cand)[:, :2], axis=1) < 0.08) & (P[:, 2] < cand[2] + 0.05) & (P[:, 2] > tip[2] - 0.40)
            if near.sum() < 20:
                return (hit, tip, 'the surface the finger points at') if hit is not None else None
            zt = float(np.percentile(P[near, 2], 20))
            obj = near & (P[:, 2] > zt + 0.025)
            if obj.sum() >= 15:
                # 27/11 lab 182933 (the gripper a bit off the object): the whole object grown from the point nearest the ray through
                # neighbouring 1.5 cm voxels over the table, its centre (not the part within 8 cm of the pointed spot)
                rel2 = P[obj] - tip
                s2 = rel2 @ d
                seed = P[obj][np.argmin(np.linalg.norm(rel2 - np.outer(s2, d), axis=1))]
                lowp = (P[:, 2] > zt + 0.015) & (P[:, 2] < tip[2] + 0.05) & (np.linalg.norm((P - seed)[:, :2], axis=1) < 0.30)
                Q = P[lowp]
                vox = np.floor(Q / 0.015).astype(int)
                keys = {tuple(v) for v in vox}
                grown, todo = {tuple(np.floor(seed / 0.015).astype(int))}, [tuple(np.floor(seed / 0.015).astype(int))]
                while todo and len(grown) < 4000:
                    x0, y0, z0 = todo.pop()
                    for dx in (-1, 0, 1):
                        for dy in (-1, 0, 1):
                            for dz in (-1, 0, 1):
                                k = (x0 + dx, y0 + dy, z0 + dz)
                                if k in keys and k not in grown:
                                    grown.add(k)
                                    todo.append(k)
                inside = np.array([tuple(v) in grown for v in vox])
                O = Q[inside] if inside.sum() >= 15 else P[obj]
                return np.array([np.median(O[:, 0]), np.median(O[:, 1]), np.percentile(O[:, 2], 95)]), tip, f'an object ({int(obj.sum())} points over the table)'
            if hit is not None:
                return hit, tip, 'the surface the finger points at'
            return np.array([cand[0], cand[1], zt]), tip, 'the table under the pointed spot'
        except Exception as error:  # noqa: BLE001  never in the way of the tracking
            self.get_logger().warn(f'inspect: {error}', throttle_duration_sec=2.0)
            return None

    def body_axes(self, pose, shape, depth_image, encoding):
        """25/11 (the user: "the gesture takes ME as the reference: a move parallel to my shoulders moves it only sideways"): the person's
        left / right shoulder and nose in the target frame, appended to the gesture string (no new topic; 3 depth patches a frame):
        ' shoulders=lx,ly,lz,rx,ry,rz nose=x,y,z' (nose omitted when not seen) + torso_axes + ' hips=...', '' without both shoulders."""
        try:
            if pose is None:
                return ''
            vis = float(getattr(self.selector, 'pose_min_visibility', 0.5))
            pts = {}
            for i in (11, 12, 0, 23, 24):   # 1/12: + the hips (the gesture's body frame, the observer's in play)
                q = pose.landmark[i]
                if float(q.visibility) < vis:
                    continue
                p = self.landmark_to_3d(q, shape, depth_image, encoding)
                if p is not None:
                    pts[i] = self.apply_transform(p)
            if 11 not in pts or 12 not in pts:
                return ''
            out = ' shoulders=' + ','.join(f'{v:.3f}' for v in np.r_[pts[11], pts[12]])
            out += ' nose=' + ','.join(f'{v:.3f}' for v in pts[0]) if 0 in pts else ''
            # 1/12: the torso (gesture.torso_axis) and the hips when both are seen (the observer's in play)
            out += self.torso_axes(pose, shape, depth_image, encoding, vis)
            if 23 in pts and 24 in pts:
                out += ' hips=' + ','.join(f'{v:.3f}' for v in np.r_[pts[23], pts[24]])
            return out
        except Exception:  # noqa: BLE001  never in the way of the tracking
            return ''

    def torso_axes(self, pose, shape, depth_image, encoding, vis, inset=0.2):
        """1/12 (the user at 0 deg: the shoulder line 20 deg off, the hips 25, the ears 36, all the same way; the hips measured 17 cm wide:
        seen three-quarters, the depth of a keypoint on the body's edge is the background or the near side). Recorded for the offline
        comparison, NOT used by the gesture yet: ' shoulders_in=' / ' hips_in=' the two points of a pair moved `inset` of the way
        towards each other (on the torso, not its edge), ' torso_n=nx,ny,nz' the normal of a plane fitted to the depth inside the
        shoulders-hips quadrilateral shrunk by `inset` (target frame, towards the camera side), with the number of points."""
        lm = pose.landmark
        ids = (11, 12, 23, 24)
        if any(float(lm[i].visibility) < vis for i in ids):
            return ''
        P = {i: np.array([lm[i].x, lm[i].y]) for i in ids}
        out = ''
        for key, (a, b) in (('shoulders_in', (11, 12)), ('hips_in', (23, 24))):
            pa = P[a] + inset * (P[b] - P[a])
            pb = P[b] + inset * (P[a] - P[b])
            qa = self.landmark_to_3d(SimpleNamespace(x=pa[0], y=pa[1]), shape, depth_image, encoding)
            qb = self.landmark_to_3d(SimpleNamespace(x=pb[0], y=pb[1]), shape, depth_image, encoding)
            if qa is not None and qb is not None:
                out += f' {key}=' + ','.join(f'{v:.3f}' for v in np.r_[self.apply_transform(qa), self.apply_transform(qb)])
        c = np.mean([P[i] for i in ids], axis=0)
        sl, sr, hl, hr = [c + (1.0 - inset) * (P[i] - c) for i in ids]
        pts = []
        for s_ in np.linspace(0.0, 1.0, 8):
            top, bot = sl + s_ * (sr - sl), hl + s_ * (hr - hl)
            for t_ in np.linspace(0.0, 1.0, 8):
                q = top + t_ * (bot - top)
                p3 = self.landmark_to_3d(SimpleNamespace(x=q[0], y=q[1]), shape, depth_image, encoding)
                if p3 is not None:
                    pts.append(self.apply_transform(p3))
        if len(pts) >= 20:
            X = np.array(pts)
            med = np.median(X, axis=0)
            X = X[np.abs(X - med).max(axis=1) <= 0.35]   # the background seen through a gap: out
            if len(X) >= 20:
                n = np.linalg.svd(X - X.mean(axis=0), full_matrices=False)[2][-1]
                cam = self.camera_translation - X.mean(axis=0)
                n = n if float(n @ cam) >= 0 else -n
                out += ' torso_n=' + ','.join(f'{v:.3f}' for v in n) + f' torso_k={len(X)}'
        return out

    def landmark_to_3d(self, landmark, rgb_shape, depth_image, depth_encoding, fallback_depth=None):
        """Normalised landmark -> camera point, depth = median of a 5x5 patch (or fallback_depth)."""
        h, w = rgb_shape[:2]
        u = int(np.clip(round(landmark.x * (w - 1)), 0, w - 1))
        v = int(np.clip(round(landmark.y * (h - 1)), 0, h - 1))
        depth = self.median_depth(depth_image, depth_encoding, u, v)
        depth = fallback_depth if depth is None else depth
        if depth is None:
            return None

        return np.array([(u - self.cx) * depth / self.fx, (v - self.cy) * depth / self.fy, depth], dtype=float)

    @staticmethod
    def median_depth(depth_image, encoding, u, v, radius=2):
        h, w = depth_image.shape[:2]
        patch = depth_image[max(0, v - radius):min(h, v + radius + 1),
                            max(0, u - radius):min(w, u + radius + 1)]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size == 0:
            return None

        depth = float(np.median(valid))
        if encoding in ('16UC1', 'mono16') or depth_image.dtype == np.uint16:
            depth *= 0.001
        return depth if 0.10 <= depth <= 3.00 else None

    def apply_transform(self, point):
        return self.camera_rotation @ point + self.camera_translation

    def gesture_of(self, hand, side, pose, shape, image=None):
        """'thumbs_up' | 'fist' | 'open' | None (hand_gesture.gesture). 11/11 webcam test: on RTMW's whole-body keypoints the
        thumb of a fist lands over the knuckles, a fist read as a thumb up (0 STOP in 7 tries); with the hand model on the hand
        crop (hand_keypoints, ~3 ms) both were right. The hand model runs only for a hand with the fingers curled."""
        if hand is None:
            return None
        elbow = wrist = None
        if pose is not None and int(side) in self.POSE_ARM:
            wrist_i, elbow_i = self.POSE_ARM[int(side)]
            wrist, elbow = (self.selector._pose_xy(pose, i, 0.5) for i in (wrist_i, elbow_i))
        landmarks = hand.landmark
        if (image is not None and self.gesture_hand_model and hand_gesture.curled(landmarks, shape)
                and hasattr(self.detector, 'hand_keypoints')):
            keypoints = self.hand_keypoints_once(image, hand)
            if keypoints is not None:
                landmarks = [SimpleNamespace(x=float(u) / shape[1], y=float(v) / shape[0]) for u, v in keypoints]
        return hand_gesture.gesture(landmarks, shape, elbow, wrist)  # 11/11: thumb up = start, raised fist = stop

    def on_gesture_mode(self, msg):
        if bool(msg.data) != self.gesture_hand_model:
            self.gesture_hand_model = bool(msg.data)
            self.get_logger().info(f'gestures {"on: hand model for the gestures too" if msg.data else "off: no hand model for them"}')

    def hand_keypoints_once(self, image, hand_msg):
        """17/11 (Alienware lab run: the tracker at 35 Hz with a hand, stage 2 26-31 ms): the hand model ran up to 3 times a frame, the
        ACTIVE hand twice (its gesture, then its keypoints). Its result is kept for the frame: the same keypoints, one run less."""
        # keyed on the hand MESSAGE (protobuf: every .landmark access is a new wrapper object) and the image, the objects themselves
        cached = getattr(self, '_kp_cache', None)
        if cached is not None and cached[0] is image and cached[1] is hand_msg:
            return cached[2]
        keypoints = self.detector.hand_keypoints(image, hand_msg.landmark)
        self._kp_cache = (image, hand_msg, keypoints)
        return keypoints

    def on_hand_request(self, msg):
        side = {'left': RAW.HAND_LEFT, 'right': RAW.HAND_RIGHT}.get(msg.data.strip().lower(), RAW.HAND_UNKNOWN)
        self.selector.requested = int(side)
        self.get_logger().info(f"hand requested: {msg.data.strip().lower() if side != RAW.HAND_UNKNOWN else 'auto'}")

    def landmarks_3d(self, hand, ids, shape, depth, encoding):
        """Camera points of `ids`; a landmark without depth takes the median depth of the others
        (if at least two agree within 15 cm). Returns (points, directly measured, any filled)."""
        points = {i: self.landmark_to_3d(hand[i], shape, depth, encoding) for i in ids}
        direct = {i: points[i] is not None for i in ids}
        depths = [p[2] for p in points.values() if p is not None]
        filled = False

        if len(depths) >= 2:
            reference = float(np.median(depths))
            consistent = [d for d in depths if abs(d - reference) <= 0.15]
            if len(consistent) >= 2:
                reference = float(np.median(consistent))
                for i in ids:
                    if points[i] is None:
                        points[i] = self.landmark_to_3d(hand[i], shape, depth, encoding,
                                                        fallback_depth=reference)
                        filled = True

        return points, direct, filled

    def candidate_palm(self, hand_landmarks, shape, depth, encoding):
        """Palm of a candidate hand for the selector: mean of MCP 5, 9, 17 in the target frame."""
        points, _, _ = self.landmarks_3d(hand_landmarks.landmark, (5, 9, 17), shape, depth, encoding)
        if any(p is None for p in points.values()):
            return None

        palm = np.array([self.apply_transform(p) for p in points.values()], dtype=float)
        return palm.mean(axis=0) if np.isfinite(palm).all() else None

    # ------------------------------------------------------------ palm plane
    def palm_plane(self, hand, shape, depth, encoding, right):
        """(normal, anchor) of the palm in the target frame (palm_normal_method):
          depth     : PCA plane of the RGB-D points 0/5/9/13/17 (>= 4, with 0, 5, 17); the normal keeps the
                      PCA sign, anchor = (index - wrist) x (pinky - wrist) resolves it downstream
          mediapipe : MediaPipe 3D landmarks, signed out of the palm per frame; anchor = +-normal (RIGHT +)"""
        if self.palm_normal_method != 'depth' and right is not None:
            h, w = shape[:2]
            V = np.array([[p.x * w, p.y * h, p.z * w] for p in hand])  # weak perspective
            n = unit(self.camera_rotation @ signed_palm_normal(V, right))
            return (None, None) if n is None else (n, n if right else -n)

        points = {}
        for i in self.GEOMETRY_LANDMARK_IDS:
            p = self.landmark_to_3d(hand[i], shape, depth, encoding)
            if p is not None and np.isfinite(p := self.apply_transform(p)).all():
                points[i] = np.asarray(p, dtype=float)
        if len(points) < 4 or not all(i in points for i in (0, 5, 17)):
            return None, None

        P = np.stack(list(points.values()))
        centred = P - np.mean(P, axis=0)
        try:
            values, vectors = np.linalg.eigh(centred.T @ centred / len(P))
        except np.linalg.LinAlgError:
            return None, None

        normal = unit(vectors[:, np.argmin(values)])
        anchor = unit(np.cross(points[5] - points[0], points[17] - points[0]))
        return (None, None) if normal is None or anchor is None else (normal, anchor)

    @staticmethod
    def model_landmarks(hand, keypoints, shape):
        """ACTIVE hand: mean of the RTMW and hand model keypoints (RTMPose-m on the hand crop, hand_keypoints) when
        the two agree (median distance < 0.3 hand sizes), else RTMW. Their errors are partly independent: 17/10, 6
        bags, triangle vertex jitter -15-30 % (D405 bag, hand at 1.3 m: 2.8 -> 2.0 px median), tracking, gaps, +200 ms
        prediction, Hz and latency unchanged. The hand model alone: more outliers (p90 +40 % on rosbag2); One-Euro
        filtered: gaps > 0.5 s (report 17/10)."""
        h, w = shape[:2]
        rtmw = np.array([[p.x * w, p.y * h] for p in hand])
        if np.median(np.linalg.norm(keypoints - rtmw, axis=1)) >= 0.3 * max(float(np.ptp(rtmw, axis=0).max()), 10.0):
            return hand
        return [SimpleNamespace(x=u / w, y=v / h, visibility=p.visibility)
                for p, (u, v) in zip(hand, 0.5 * (keypoints + rtmw))]

    def smooth_chirality(self, side, t, chirality):
        """Chirality of the same hand averaged over the last frames (0.5 / 0.5, restarted after 0.5 s): one frame
        with a misplaced keypoint does not flip the palm."""
        average, stamp = self._chirality.get(side, (None, -1e9))
        average = chirality if t - stamp > 0.5 else 0.5 * chirality + 0.5 * average
        self._chirality[side] = (average, t)
        return average

    def palm_up_side_down(self, keypoints, side, right, t, shape, depth, encoding):
        """Palm normal from the hand model keypoints (RtmwHandDetector.hand_keypoints) -> (normal, +-normal).
        Back of the hand seen: averaged chirality >= palm_chirality_min. Normal = plane of the keypoints
        0/5/9/13/17 with depth, towards the camera when the palm is seen (SIDE = |z| < 0.5, palm tilted > 60 deg);
        with an object and the palm seen the depth is on the object, so vertical (camera above: palm seen = UP).
        With an object and a weak back view (< palm_down_chirality: side grip, pen thumb up) it stays SIDE, not
        DOWN. 12/10, user labels, 7 bags: palm / back right on 109 of 112 side hands (report 12/10)."""
        holding = self.selector.held_object(side, t)
        chirality = self.smooth_chirality(side, t, palm_chirality(keypoints, right))
        back = chirality >= self.palm_chirality_min
        h, w = shape[:2]
        points = {i: self.landmark_to_3d(SimpleNamespace(x=keypoints[i][0] / w, y=keypoints[i][1] / h),
                                         shape, depth, encoding) for i in self.GEOMETRY_LANDMARK_IDS}
        points = {i: self.apply_transform(p) for i, p in points.items() if p is not None}
        above = not points or self.camera_translation[2] > np.mean([p[2] for p in points.values()])
        up = back != above
        n = np.array([0.0, 0.0, 1.0 if up else -1.0])
        if (back or not holding) and len(points) >= 4 and all(i in points for i in (0, 5, 17)):
            P = np.stack(list(points.values()))
            plane = unit(np.linalg.eigh((P - P.mean(0)).T @ (P - P.mean(0)))[1][:, 0])
            if plane is not None:  # palm seen: the normal points to the camera (a SIDE palm too, whatever its z)
                n = plane if (plane @ (self.camera_translation - P.mean(0)) > 0.0) != back else -plane
                if holding and chirality < self.palm_down_chirality and n[2] < -0.45 and np.linalg.norm(n[:2]) > 1e-3:
                    n = np.r_[n[:2] / np.linalg.norm(n[:2]) * np.sqrt(1.0 - 0.45 ** 2), -0.45]
        return n, (n if right else -n)

    def vote_up_down(self, hand, shape, depth, encoding, right, plane, anchor):
        """Palm UP / DOWN without the hand model (MediaPipe): majority of three cues, the normal deciding a tie:
          normal  z of the normal with the sign the state estimator would give it
          fingers MCP 9 -> middle tip 12 above the horizontal = UP (needs both depths, 2 cm apart)
          thumb   camera facing the person: LEFT hand with the thumb (1-4) right of the MCPs in the image
                  = UP, RIGHT hand the mirror
        The normal is flipped to the majority and passed pre-signed (anchor = +-normal)."""
        if plane is None or anchor is None or right is None:
            return plane, anchor
        n = plane if np.dot(plane, anchor if right else -anchor) >= 0.0 else -plane
        mcp, tip = (self.landmark_to_3d(hand[i], shape, depth, encoding) for i in (9, 12))
        thumb_x, mcp_x = np.mean([hand[i].x for i in (1, 2, 3, 4)]), np.mean([hand[i].x for i in (5, 9, 13, 17)])
        votes = [n[2] > 0.0, (thumb_x > mcp_x) != right]
        if mcp is not None and tip is not None and np.linalg.norm(tip - mcp) > 0.02:
            votes.append(float((self.camera_rotation @ (tip - mcp))[2]) > 0.0)
        up = sum(votes) * 2 > len(votes) if len(votes) == 3 else votes[0]
        n = n if (n[2] > 0.0) == up else -n
        return n, (n if right else -n)

    # ------------------------------------------------------------ lost ACTIVE hand
    def _pose_point(self, pose, index, shape, depth, encoding):
        if pose is None or pose.landmark[index].visibility < 0.5:
            return None
        return self.landmark_to_3d(pose.landmark[index], shape, depth, encoding)

    def _store_arm_anchor(self, pose, side, points_camera, shape, depth, encoding, t):
        """Palm landmarks relative to the pose wrist, while the hand is observed."""
        if side not in self.POSE_ARM or any(points_camera.get(i) is None for i in self.LANDMARK_IDS):
            return

        wrist = self._pose_point(pose, self.POSE_ARM[side][0], shape, depth, encoding)
        points = np.array([points_camera[i] for i in self.LANDMARK_IDS])
        if wrist is None or np.linalg.norm(points.mean(0) - wrist) > 0.25:  # wrist depth on background
            return
        elbow = self._pose_point(pose, self.POSE_ARM[side][1], shape, depth, encoding)
        self._arm_anchor = (t, side, points - wrist, wrist, elbow)

    def _arm_prediction(self, pose, shape, depth, encoding, t):
        """Lost ACTIVE hand: pose wrist (RGB-D) + last wrist->palm offsets, rotated with the
        forearm. Offline (6 bags): 1.4 cm median at 0.2 s, 2.0 cm at 1 s, against 2.1 / 10 cm
        of a constant-velocity prediction. Only extends the hand being tracked."""
        anchor = self._arm_anchor
        if anchor is None or not 0.0 < t - anchor[0] <= self.arm_bridge_s:
            return None

        t0, side, offsets, wrist0, elbow0 = anchor
        if side != self.selector.active:
            return None
        wrist = self._pose_point(pose, self.POSE_ARM[side][0], shape, depth, encoding)
        if wrist is None or np.linalg.norm(wrist - wrist0) > 0.1 + 2.0 * (t - t0):  # <= 2 m/s
            return None

        # rotate the offsets with the forearm (elbow -> wrist), when both elbows are seen
        elbow = self._pose_point(pose, self.POSE_ARM[side][1], shape, depth, encoding)
        R = np.eye(3)
        if elbow is not None and elbow0 is not None:
            a, b = wrist0 - elbow0, wrist - elbow
            if min(np.linalg.norm(a), np.linalg.norm(b)) > 0.05:
                R = Rotation.align_vectors([b], [a])[0].as_matrix()

        return side, list(wrist + offsets @ R.T)

    def _publish_gripper_hand(self, stamp, t, start_time):
        """ACTIVE hand lost by the main camera but seen by the gripper camera near its
        last position (<= 1 s, <= 1 m/s): publish that measurement."""
        last = self._last_active
        if self.gripper is None or last is None or not 0.0 < t - last[0] <= 1.0:
            return False
        side = last[1]
        if side != self.selector.active:
            return False
        hand = self.gripper.hand_near(last[2], t, 0.15 + 1.0 * (t - last[0]))
        if hand is None:
            return False

        right = side == RAW.HAND_RIGHT
        n = self.gripper.palm_normal(hand, right)
        # moved by the offset between the two cameras on the same hand in the last 2 s (calibrations and opposite
        # sides of the hand, ~5 cm on the D405 bag 14/10): unmoved, every switch was a palm jump of that size
        recent = [d for s, d in self._gripper_offsets if 0.0 <= t - s <= 2.0]
        offset = np.median(recent, axis=0) if len(recent) >= 3 else np.zeros(3)
        points = [None if p is None else p + offset for p in hand['pts']]
        valid = [p for p in points if p is not None]
        self.publish_tracking(
            stamp, RAW.TRACKING_FULL if len(valid) == 4 else RAW.TRACKING_PARTIAL, points,
            [RAW.DIRECT if p is not None else RAW.INVALID for p in points], start_time,
            handedness=side,
            palm_plane_normal=n,
            palm_anchor_cross=None if n is None else (n if right else -n))
        self._last_active = (t, side, np.mean(valid, axis=0))
        return True

    # ------------------------------------------------------------ stage 1: front-end
    def image_callback(self, rgb_msg, depth_msg):
        start_time = time.perf_counter()
        try:
            image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')
        except Exception as error:
            self.get_logger().warn(f'Error in cv_bridge: {error}', throttle_duration_sec=2.0)
            return

        front = self.detector.process(
            image, depth_image, 1e-3 if depth_msg.encoding in ('16UC1', 'mono16') else 1.0, self.fx,
            rgb_msg.header.stamp.sec + 1e-9 * rgb_msg.header.stamp.nanosec)
        self._timing['stage1'].append(1e3 * (time.perf_counter() - start_time))

        try:
            self._frames.put_nowait((rgb_msg, depth_msg, image, depth_image, front, start_time))
        except queue.Full:
            self.get_logger().warn('Tracker stage 2 behind: frame dropped', throttle_duration_sec=2.0)

    def _frame_worker(self):
        while not self._stopping.is_set():
            try:
                job = self._frames.get(timeout=0.2)
            except queue.Empty:
                continue

            t0 = time.perf_counter()
            try:
                self._finish_frame(*job)
            except Exception as error:  # keep the worker alive
                if not rclpy.ok():  # 13/11 self-test: the publisher gone at the Ctrl-C, not a fault
                    return
                self.get_logger().error(f'Tracker stage 2: {error}', throttle_duration_sec=2.0)
            self._log_timing(job[0].header.stamp, 1e3 * (time.perf_counter() - t0))

    def _log_timing(self, stamp, stage2_ms):
        """Every 150 frames: rate, stage times, camera frames skipped (gaps in the stamps)."""
        tm = self._timing
        tm['stage2'].append(stage2_ms)
        tm['stamps'].append(stamp.sec + 1e-9 * stamp.nanosec)
        if len(tm['stamps']) < 150:
            return

        st = np.array(tm['stamps'])
        gaps = np.diff(st)
        period = max(float(gaps.min()), 1e-3)
        skipped = int(np.sum(np.maximum(np.round(gaps / period) - 1, 0)))
        self.get_logger().info(
            f'Tracker {len(gaps) / (st[-1] - st[0]):.1f} Hz | stage1 {np.median(tm["stage1"]):.0f}/'
            f'{np.percentile(tm["stage1"], 95):.0f} ms | stage2 {np.median(tm["stage2"]):.0f}/'
            f'{np.percentile(tm["stage2"], 95):.0f} ms (median/p95) | '
            f'camera frames skipped {skipped}/{len(gaps) + skipped}')
        for v in tm.values():
            v.clear()

    # ------------------------------------------------------------ stage 2: ACTIVE hand -> HandTrackingRaw
    def _finish_frame(self, rgb_msg, depth_msg, image, depth_image, front, start_time):
        stamp, encoding, shape = rgb_msg.header.stamp, depth_msg.encoding, image.shape
        stamp_s = stamp.sec + 1e-9 * stamp.nanosec
        result = self.detector.complete(
            front, image, depth_image, 1e-3 if encoding in ('16UC1', 'mono16') else 1.0, stamp_s)
        debug_image = image.copy() if self.publish_debug else None

        active_side, hand_landmarks, standby_side, standby_landmarks = self.selector.select(
            result, lambda lms: self.candidate_palm(lms, shape, depth_image, encoding), stamp)
        if self.selector.requested in (RAW.HAND_LEFT, RAW.HAND_RIGHT) and getattr(self.selector, 'wrong_debug', None):
            self.get_logger().info(f'hand asked: {self.selector.wrong_debug}', throttle_duration_sec=1.0)
        if self.selector.wrong_hand in (RAW.HAND_LEFT, RAW.HAND_RIGHT) and time.monotonic() - getattr(self, '_wrong_t', -1e9) >= 0.5:
            self._wrong_t = time.monotonic()   # at most 2 Hz: the voice says it at most every 8 s
            self.wrong_hand_pub.publish(String(data='left' if self.selector.wrong_hand == RAW.HAND_LEFT else 'right'))
            self.get_logger().info(f"wrong hand held out: {'left' if self.selector.wrong_hand == RAW.HAND_LEFT else 'right'}",
                                   throttle_duration_sec=2.0)
        try:
            labels = [self.gesture_of(h, side, result.pose_landmarks, shape, image)
                      for h, side in ((hand_landmarks, active_side), (standby_landmarks, standby_side))]
            body_txt = self.body_axes(result.pose_landmarks, shape, depth_image, encoding)
            self.gesture_publisher.publish(String(data='active=%s standby=%s' % tuple(l or 'none' for l in labels) + body_txt))
            # 1/12: the body to the observer stage (utils/interaction_observer.py: in play or not)
            body = {}
            for x in body_txt.split():
                k, _, v = x.partition('=')
                if k in ('shoulders', 'hips', 'nose'):
                    try:
                        a = np.array([float(c) for c in v.split(',')])
                    except ValueError:
                        continue
                    if a.size == (3 if k == 'nose' else 6) and np.isfinite(a).all():
                        body[k] = a
            self.distance_stage.observe_body(self.get_clock().now().nanoseconds * 1e-9, body)
        except Exception as error:  # never in the way of the tracking
            if rclpy.ok():
                self.get_logger().warn(f'gesture: {error}', throttle_duration_sec=5.0)
        if debug_image is not None and standby_landmarks is not None:  # standby: drawn only, never tracked
            overlay = debug_image.copy()
            mp.solutions.drawing_utils.draw_landmarks(
                overlay, standby_landmarks, mp.solutions.hands.HAND_CONNECTIONS,
                mp.solutions.drawing_utils.DrawingSpec(color=(185, 185, 185), thickness=1, circle_radius=1),
                mp.solutions.drawing_utils.DrawingSpec(color=(150, 150, 150), thickness=1, circle_radius=1))
            debug_image[:] = cv2.addWeighted(overlay, 0.38, debug_image, 0.62, 0.0)

        if hand_landmarks is None:
            if self._publish_gripper_hand(stamp, stamp_s, start_time):
                self.get_logger().info('ACTIVE hand from the gripper camera', throttle_duration_sec=2.0)
                draw_status(debug_image, 'HAND FROM GRIPPER CAMERA')
            elif (predicted := self._arm_prediction(
                    result.pose_landmarks, shape, depth_image, encoding, stamp_s)):
                side, points_camera = predicted
                self.publish_tracking(stamp, RAW.TRACKING_ESTIMATED,
                                      [self.apply_transform(p) for p in points_camera],
                                      [RAW.ESTIMATED] * 4, start_time, handedness=side)
                draw_status(debug_image, 'HAND FROM ARM (pose)')
            else:
                self.publish_tracking(stamp, RAW.NO_HAND, [None] * 4, [RAW.INVALID] * 4, start_time)
                draw_status(debug_image, 'ACTIVE HAND NOT OBSERVED')
            self.publish_debug_image(debug_image, rgb_msg)
            return

        hand, right = hand_landmarks.landmark, active_side == RAW.HAND_RIGHT
        keypoints = self.hand_keypoints_once(image, hand_landmarks) if hasattr(self.detector, 'hand_keypoints') else None
        if keypoints is not None:
            hand = self.model_landmarks(hand, keypoints, shape)
        plane, anchor = self.palm_plane(hand, shape, depth_image, encoding, right)
        if keypoints is not None:
            plane, anchor = self.palm_up_side_down(keypoints, active_side, right, stamp_s, shape, depth_image,
                                                   encoding)
        else:
            plane, anchor = self.vote_up_down(hand, shape, depth_image, encoding, right, plane, anchor)
        if self.show_selected_landmarks and debug_image is not None:
            h, w = shape[:2]
            for i in self.GEOMETRY_LANDMARK_IDS:
                cv2.circle(debug_image, (int(np.clip(round(hand[i].x * (w - 1)), 0, w - 1)),
                                         int(np.clip(round(hand[i].y * (h - 1)), 0, h - 1))), 4, (0, 0, 255), 1)

        points_camera, direct, estimated = self.landmarks_3d(
            hand, self.LANDMARK_IDS, shape, depth_image, encoding)
        if self.palm_depth_region:
            points_camera = self.palm_depth_from_region(hand, points_camera, shape, depth_image, encoding)
        points_base = [None if points_camera[i] is None else self.apply_transform(points_camera[i])
                       for i in self.LANDMARK_IDS]
        types = [RAW.DIRECT if direct[i] else (RAW.ESTIMATED if points_camera[i] is not None else RAW.INVALID)
                 for i in self.LANDMARK_IDS]
        valid_count = sum(p is not None for p in points_base)
        state = (RAW.INVALID_DEPTH if valid_count == 0
                 else RAW.TRACKING_PARTIAL if valid_count < 4
                 else RAW.TRACKING_ESTIMATED if RAW.ESTIMATED in types
                 else RAW.TRACKING_FULL)

        if valid_count:
            palm = np.mean([p for p in points_base if p is not None], axis=0)
            self._last_active = (stamp_s, int(active_side), palm)
            # the gripper camera sees the palm from close by: its normal wins
            seen = None if self.gripper is None else self.gripper.hand_near(palm, stamp_s, 0.06)
            n = None if seen is None else self.gripper.palm_normal(seen, right)
            if n is not None:
                plane, anchor = n, (n if right else -n)
            same = None if self.gripper is None or valid_count < 4 else self.gripper.hand_near(palm, stamp_s, 0.15)
            if same is not None and all(p is not None for p in same['pts']):
                self._gripper_offsets.append((stamp_s, palm - np.mean(same['pts'], axis=0)))

        # 21 points for the grasp filters: a depth farther than 10 cm from the hand median (table or object behind a
        # finger: thumb 23 cm from the wrist on the D405 bag) takes the median, along the same pixel ray
        cam = [None if lm.visibility <= 0.3 else self.landmark_to_3d(lm, shape, depth_image, encoding) for lm in hand]
        z = np.median([p[2] for p in cam if p is not None]) if any(p is not None for p in cam) else None
        hand_points = [np.full(3, np.nan) if p is None
                       else self.apply_transform(p if abs(p[2] - z) <= 0.10 else p * z / p[2]) for p in cam]
        self.publish_tracking(stamp, state, points_base, types, start_time, handedness=int(active_side),
                              palm_plane_normal=plane, palm_anchor_cross=anchor, hand_points=hand_points)
        self._inspect_step(hand, shape, depth_image, encoding, result, image)
        self._store_arm_anchor(result.pose_landmarks, int(active_side), points_camera, shape, depth_image,
                               encoding, stamp_s)

        if points_base[0] is None:
            draw_status(debug_image, 'INVALID WRIST DEPTH')
            # 13/11: a hole in the depth at the wrist (too close, a reflection): the frame is skipped, not a fault of the pipeline
            self.get_logger().info('Hand detected, but wrist depth is invalid: frame skipped', throttle_duration_sec=2.0)
        elif all(p is not None for p in points_base):
            draw_status(debug_image, 'TRACKING ESTIMATED' if estimated else 'TRACKING FULL')
        else:
            draw_status(debug_image, 'TRACKING WRIST')
        self.publish_debug_image(debug_image, rgb_msg)

    # ------------------------------------------------------------ publishing
    def publish_tracking(self, stamp, tracking_state, points, measurement_types, start_time,
                         handedness=None, palm_plane_normal=None, palm_anchor_cross=None, hand_points=()):
        msg = HandTrackingRaw()
        msg.header.stamp, msg.header.frame_id = stamp, self.target_frame
        msg.tracking_state = int(tracking_state)
        msg.landmark_ids = list(self.LANDMARK_IDS)
        msg.valid = [p is not None for p in points]
        msg.measurement_type = [int(m) for m in measurement_types]
        msg.processing_latency_ms = float(1000.0 * (time.perf_counter() - start_time))
        msg.handedness = int(RAW.HAND_UNKNOWN if handedness is None else handedness)
        msg.handedness_score = 0.0 if handedness is None else 1.0
        msg.palm_plane_valid = palm_plane_normal is not None and palm_anchor_cross is not None
        if msg.palm_plane_valid:
            msg.palm_plane_normal = Vector3(x=float(palm_plane_normal[0]), y=float(palm_plane_normal[1]),
                                            z=float(palm_plane_normal[2]))
            msg.palm_anchor_cross = Vector3(x=float(palm_anchor_cross[0]), y=float(palm_anchor_cross[1]),
                                            z=float(palm_anchor_cross[2]))
        msg.positions = [Point() if p is None else Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                         for p in points]
        msg.hand_points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in hand_points]
        self.tracking_publisher.publish(msg)
        self.kalman_stage.callback(msg)

    def publish_debug_image(self, image, original_msg):
        if not self.publish_debug:
            return
        if image is None:
            self.debug_image_publisher.publish(original_msg)
            return
        self.draw_gesture_reference(image)
        msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        msg.header = original_msg.header
        self.debug_image_publisher.publish(msg)

    def draw_gesture_reference(self, image):
        """27/11 (the user: "in gesture, show my palm's dot and the reference"): while handover_manager publishes the gesture's reference
        point, a ring there (yellow; green with the palm within 12 cm) and a dot on the ACTIVE palm, both from the base frame."""
        ref = self._gesture_ref
        if ref is None or time.monotonic() - ref[0] > 0.5:
            return
        def px(p):
            c = self.camera_rotation.T @ (np.asarray(p, float) - self.camera_translation)
            return None if c[2] <= 0.05 else (int(self.fx * c[0] / c[2] + self.cx), int(self.fy * c[1] / c[2] + self.cy))
        palm = self._last_active[2] if self._last_active is not None and time.time() - self._last_active[0] < 0.5 else None
        near = palm is not None and float(np.linalg.norm(palm - ref[1])) <= 0.12
        r, q = px(ref[1]), px(palm) if palm is not None else None
        if r is not None:
            cv2.circle(image, r, 18, (0, 200, 0) if near else (0, 220, 255), 3)
            cv2.putText(image, 'gesture ref', (r[0] + 22, r[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)
        if q is not None:
            cv2.circle(image, q, 7, (0, 255, 0), -1)
            if r is not None and not near:
                cv2.line(image, q, r, (0, 220, 255), 1)

    def destroy_node(self):
        self._stopping.set()
        self._worker.join(timeout=1.0)
        self.detector.stop()
        self.distance_stage.reader.destroy_node()
        self.distance_stage.destroy_node()
        super().destroy_node()


class HandStagesOnly(Node):
    """hand_tracker without the camera (FR3 twin, 1/12/2026): the tracker's stages (Kalman, hand state W75, distance and
    observer) on a HandTrackingRaw that someone else publishes, e.g. the twin's simulated tracker (grasp_sim.py). Same node
    name and parameters (config/hand_tracking.yaml), same output topics as hand_tracker.
      ros2 run franka_thales_experiments hand_tracker --raw-input /handover/hand_tracking_raw"""

    def __init__(self, raw_topic):
        super().__init__('hand_tracker')
        config_dir = get_package_share_directory('franka_thales_experiments') + '/config/'
        with open(config_dir + 'camera_extrinsics.yaml', 'r', encoding='utf-8') as file:
            t = yaml.safe_load(file)['translation']
        self.camera_translation = np.array([t['x'], t['y'], t['z']], float)
        from franka_thales_experiments.nodes.hand_distance import HandoverDistanceEstimator
        self.distance_stage = HandoverDistanceEstimator(stage_clock=self.get_clock(), host=self)
        self.state_stage = HandStateStage(self, next_stage=self.distance_stage)
        self.kalman_stage = KalmanStage(self, next_stage=self.state_stage)
        self.create_subscription(HandTrackingRaw, raw_topic, self.kalman_stage.callback, 10)
        self.get_logger().info(f'hand_tracker stages only, on {raw_topic} (no camera)')

    def destroy_node(self):
        self.distance_stage.reader.destroy_node()
        self.distance_stage.destroy_node()
        super().destroy_node()


def main(args=None):
    import sys
    argv = list(sys.argv if args is None else args)
    if '--raw-input' in argv:
        topic = argv[argv.index('--raw-input') + 1]
        rclpy.init(args=args)
        quiet_shutdown.install()
        node = HandStagesOnly(topic)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return
    rclpy.init(args=args)
    quiet_shutdown.install()
    node = HumanHandTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C / launch shutdown
        pass
    except Exception:
        if quiet_shutdown.still_running():  # otherwise a shutdown race (context closing at the Ctrl-C)
            raise
    finally:
        if node.gripper is not None:
            node.gripper.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
