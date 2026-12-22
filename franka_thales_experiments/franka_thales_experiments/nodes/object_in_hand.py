#!/usr/bin/env python3
"""Object held by the ACTIVE hand: presence, mask, box and size, in real time.

YOLO on a metric crop around the active palm in a worker thread: on the D405 while the palm is in its
image, else on the D455. A gate rejects what a held object cannot be (much larger than the hand, away from the palm
depth, lying on the arm, only touched). Two concordant detections confirm or release it; between detections the
outline follows the palm, so /handover/hand_object goes out at HandState rate with the detection frame's stamp."""

import os
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from franka_thales_msgs.msg import HandObjectState, HandState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, Int8, Int32
from sensor_msgs.msg import CameraInfo, Image
from franka_thales_experiments.utils.params import yaml_params
from franka_thales_experiments.utils import object_detection as OIH
from franka_thales_experiments.utils.object_detection import (ARM_LINKS, ARM_R, D405_FX_640, JUMP_M, MAX_CENTROID_M, MAX_LATERAL_M, MODELS_ROOT, NEAR_HAND_PX_640, ON_ARM, RawImage, SWITCH_FRAMES, TF_AHEAD_MAX_S, TF_WAIT_S, YOLO_WEIGHTS, measure, observation_fresh, outline_px, raw_image_view, stamp)


class Grasp(Node):

    def __init__(self):
        super().__init__('object_in_hand')
        par = yaml_params(self, 'object_in_hand')
        self.confirm = int(par('confirm_detections'))
        self.release = int(par('release_detections'))
        self.release_s = float(par('release_s'))
        self.hold_s = float(par('hold_s'))
        # The state lags its image (~66-250 ms): an older state moved to the image time with the palm velocity (<= 0.15 s).
        self.max_dt = float(par('max_state_image_dt_s'))
        # both_cameras: the D405 detection on every D405 frame also while hand_object runs on the D455 (its own topics always
        # published; the follow node fuses them). ~10 ms more per frame.
        self.both = bool(par('both_cameras'))
        # replay_arm_gate (bag replays): a D405 frame counts only with the recorded and the simulated tool within 6 cm and
        # 20 deg (else as if the D405 saw no hand).
        self.arm_gate = bool(par('replay_arm_gate'))
        self.q_sim, self.q_bag, self.gate_n = None, None, [0, 0]
        if self.arm_gate:
            self.gated_pub = self.create_publisher(Bool, '/handover/d405_replay_gated', 5)
            from sensor_msgs.msg import JointState
            from franka_thales_experiments.utils.robot_description import tcp_frame, urdf_xml
            from franka_thales_experiments.utils.urdf_chain import KinematicChain
            self.gate_chain = KinematicChain.from_urdf(urdf_xml(), 'base', tcp_frame())
            from franka_thales_experiments.utils.robot_description import joint_names as _jn
            J_ = _jn()
            self.gate_cols = [self.gate_chain.joint_names.index(j) for j in J_]
            js = lambda m: (lambda d: [d[j] for j in J_] if all(j in d for j in J_) else None)(dict(zip(m.name, m.position)))
            self.create_subscription(JointState, '/NS_1/joint_states', lambda m: setattr(self, 'q_sim', js(m) or self.q_sim), 5)
            self.create_subscription(JointState, '/bag/joint_states', lambda m: setattr(self, 'q_bag', js(m) or self.q_bag), 5)
        self._side_done = None
        self.d405_hand_t = -1e9
        self.d405_any_hand_t = -1e9
        self.thin_objects = bool(par('thin_objects'))
        self.multi_piece = bool(par('multi_piece_outline'))  # every piece of the object in the outline (4/11)
        self.preserve_holes = bool(par('preserve_mask_holes'))  # 5/11: part of the best full-sim combination
        if self.preserve_holes:
            self.multi_piece = True  # the contour transport needs multiple rings for holes
        # the lab's YOLO (utils/yolo_hands.py); yolo_weights = .pt, with its TensorRT FP16 .engine next to it when there
        # (5.5 vs 11 ms, same masks; engines are per GPU). The outline is the network's mask.
        from franka_thales_experiments.utils.yolo_hands import YoloHands
        self.detector_name = 'yolo'
        yolo_weights = str(par('yolo_weights', YOLO_WEIGHTS))
        engine = os.path.splitext(yolo_weights)[0] + '.engine'
        self.detector = None
        if yolo_weights.endswith('.pt') and bool(par('yolo_tensorrt')) and os.path.exists(engine):
            try:
                self.detector, yolo_weights = YoloHands(engine, imgsz=(384, 640)), engine
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn(f'YOLO TensorRT engine not usable ({error}): the .pt')
        if self.detector is None:
            self.detector = YoloHands(yolo_weights)
        self.get_logger().info(f'object detector: light network {yolo_weights}, outline = its mask')

        ext = yaml.safe_load(open(os.path.join(
            get_package_share_directory('franka_thales_experiments'), 'config', 'camera_extrinsics.yaml')))
        t, q = ext['translation'], ext['rotation']
        self.t = np.array([t['x'], t['y'], t['z']])
        self.R = Rotation.from_quat([q['x'], q['y'], q['z'], q['w']]).as_matrix()  # camera -> base
        e = yaml.safe_load(open(os.environ.get('FR3_D405_EXTRINSICS') or os.path.join(
            get_package_share_directory('franka_thales_experiments'), 'config', 'd405_extrinsics.yaml')))
        self.link = e['parent_frame']
        self.d405_on_link = (Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(),
                             np.array([e['translation'][k] for k in 'xyz']))
        self.gripper = bool(par('gripper_camera'))
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cam, self.switch_n = 'camera', 0  # camera of the detections, frames asking to switch

        self.bridge = CvBridge()
        self.K = {}
        self.rgb = {'camera': deque(maxlen=4), 'd405': deque(maxlen=4)}
        self.n_rgb = {'camera': 0, 'd405': 0}
        self.skip = dict.fromkeys(('frames taken', 'no depth yet', 'no state within max_dt', 'state invalid / switched',
                                   'no TF', 'TF latest, not image time', 'replay: D405 of another arm pose'), 0)
        self.skip_dt = []
        self._examined = None
        self.depth = {'camera': deque(maxlen=8), 'd405': deque(maxlen=8)}
        self.states = deque(maxlen=60)
        self.lock = threading.Lock()
        self.reset()
        self.last_palm = None
        self.pub = self.create_publisher(HandObjectState, '/handover/hand_object', 10)
        self.hold_pub = self.create_publisher(Int8, '/handover/d405_hold', 10)  # each D405 frame: 1 held, 2 empty hand, 3 object alone, 0 nothing
        self.obj_mask_pub = self.create_publisher(Image, '/handover/d405_object_mask', 2)   # 10/12: the object's mask on the D405 (see the frame loop)
        self.hands_pub = self.create_publisher(Image, '/handover/d405_hands_mask', 2)  # quarter size, mono8, with the stamp of the D405 frame
        # The armed fingers are dark in two corners of the D405 image; both light = fired (or not armed).
        self.fingers_pub = self.create_publisher(Bool, '/handover/gripper_open_seen', 5)
        # publish_fingers false when nodes/gripper_state.py runs: it publishes this topic (the two boxes were wrong in 21 %).
        self.publish_fingers = bool(par('publish_fingers'))
        self.object_pub = self.create_publisher(PointStamped, '/handover/d405_object', 5)  # the likeliest object of each D405 frame, base frame
        for name, ns in (('camera', '/camera/camera/'), ('d405', '/d405/d405/'))[:1 + self.gripper]:
            self.create_subscription(CameraInfo, ns + 'aligned_depth_to_color/camera_info',
                                     lambda m, c=name: self.on_info(c, m), qos_profile_sensor_data)
            # Images arrive serialized and are deserialized only for the camera the network is on.
            self.create_subscription(Image, ns + 'color/image_raw', lambda m, n=name: self._on_rgb(n, m),
                                     qos_profile_sensor_data, raw=True)
            self.create_subscription(Image, ns + 'aligned_depth_to_color/image_raw',
                                     lambda m, n=name: self._on_depth(n, m), qos_profile_sensor_data, raw=True)
        self.create_subscription(HandState, '/handover/hand_state', self.on_state, 10)
        # On request (handover_manager at home) the D405 looks for the object hanging from the pad: /handover/d405_object.
        self.check_t = -1e9
        self.create_subscription(Bool, '/handover/gripper_check', self._on_check, 5)
        # Gripper check: pixels 4-25 cm from the D405 outside the closed-empty reference (gripper_ref) = an object between the
        # fingers; /handover/gripper_object_px at the D405 rate (-1: no reference).
        self.grip_ref, self.grip_ref_mtime = None, None
        # 19/11: on the KUKA PC (kuka-thales) the reference is in the repo's models/ (scripts/capture_gripper_ref.py); the FR3 path otherwise
        default_ref = (f'{MODELS_ROOT}/gripper_ref/empty.npz' if not os.path.isdir('/ros2_ws/src/.hand_tmp')
                       else '/ros2_ws/src/.hand_tmp/gripper_ref/empty.npz')
        self.grip_ref_path = str(par('gripper_ref', default_ref))
        self.load_grip_ref()
        self.grip_px_pub = self.create_publisher(Int32, '/handover/gripper_object_px', 5)
        self.ms = deque(maxlen=400)
        self.n_arm = 0  # objects rejected on the arm since the last log
        self.create_timer(5.0, self.log_rate,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))  # sim time jumps at bag start
        # 28/11: the D455 object detector (nodes/d455_object.py, D455Part) is a part of this node, and on the D455 the two share ONE
        # YOLO inference: on the part's zoomed crop (the 480x640 engine), given to this node in its own crop's coordinates
        # (utils/shared_inference.py). Before: two processes, two networks on the same D455 frame. The part's post-processing (masks,
        # evidence) runs right after, in this worker too: one thread (two inference threads in one process slowed each other 5-10x
        # on 27/11; the part's post-processing in a thread of its own slowed this worker as well, GIL). On the 19/11 replay: the
        # same grasps as the two processes, ~0.3 core less.
        self.d455 = None
        self.shared = deque(maxlen=4)   # utils/shared_inference.SharedInference of the last D455 frames
        if bool(par('d455_part')):
            from franka_thales_experiments.nodes.d455_object import D455Part
            self.d455 = D455Part(self)
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.worker, daemon=True)
        self.thread.start()

    def load_grip_ref(self):
        """(Re)load the closed empty gripper reference when its file is new or changed (captured while the node runs)."""
        try:
            mtime = os.path.getmtime(self.grip_ref_path)
        except OSError:
            return
        if mtime == self.grip_ref_mtime:
            return
        try:
            self.grip_ref = cv2.dilate(np.load(self.grip_ref_path)['near'].astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
            self.grip_ref_mtime = mtime
            self.get_logger().info(f'gripper reference {self.grip_ref_path}: {int(self.grip_ref.sum())} px of closed empty gripper')
        except Exception as error:  # noqa: BLE001  a file being written: next time
            self.get_logger().warn(f'gripper reference not read: {error}')

    def _on_check(self, msg):
        if msg.data:
            self.check_t = self.get_clock().now().nanoseconds * 1e-9
            self.load_grip_ref()

    def checking(self):
        return self.get_clock().now().nanoseconds * 1e-9 - self.check_t <= 0.5

    def _wanted(self, name):
        # the other camera only while a switch is pending; the D405 always with both_cameras
        return name == self.cam or self.switch_n > 0 or (self.both and name == 'd405')

    def _on_rgb(self, name, raw):
        self.n_rgb[name] += 1
        if self._wanted(name):
            self.rgb[name].append(RawImage(raw))
        elif name == 'd405':
            # The gripper's fingers from EVERY D405 frame, also while the detections run on the D455 (read straight from the
            # serialized image: 0.09 ms).
            try:
                h, w, step, off = raw_image_view(raw)
                img = np.frombuffer(raw, np.uint8, count=h * step, offset=off).reshape(h, step)
                ch, sy, sx = step // w, h / 480.0, w / 640.0
                box = lambda r0, r1, c0, c1: img[int(r0 * sy):int(r1 * sy), int(c0 * sx) * ch:int(c1 * sx) * ch].mean()  # noqa: E731
                grey = box(2, 16, 560, 610), box(456, 476, 570, 630)   # the boxes of the worker (640x480 pixels)
                if self.publish_fingers:
                    self.fingers_pub.publish(Bool(data=bool(max(grey) < 45.0)))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'fingers from the D405: {e}', throttle_duration_sec=10.0)

    def _on_depth(self, name, raw):
        if self._wanted(name):
            self.depth[name].append(RawImage(raw))

    def log_rate(self):
        # only while detections are running (silent once the bag/camera stops)
        if self.ms:
            self.get_logger().info(f'{self.detector_name} {np.median(self.ms):.0f} ms/detection on {self.cam} '
                                   f'({len(self.ms) / 5.0:.1f} detections/s), '
                                   f'present={self.present}, on the arm {self.n_arm}')
            dt = f', state-image dt median {1e3 * np.median(self.skip_dt):.0f} ms' if self.skip_dt else ''
            self.get_logger().info(f'{self.cam} frames in 5 s: {self.n_rgb[self.cam]}; '
                                   + ', '.join(f'{k} {v}' for k, v in self.skip.items()) + dt)
            self.ms.clear()
            self.n_arm = 0
        self.skip = dict.fromkeys(self.skip, 0)
        self.skip_dt.clear()
        self.n_rgb = dict.fromkeys(self.n_rgb, 0)

    def reset(self):
        self.palm_ref, self.pos, self.neg, self.present = None, 0, 0, False
        self.vel_ref, self.t_ref = np.zeros(3), None
        self.obj, self.seen, self.observed = None, None, None

    def on_info(self, cam, msg):
        self.K[cam] = np.array([msg.k[0], msg.k[4], msg.k[2], msg.k[5]])
        if cam == 'd405':
            s = float(msg.k[0]) / D405_FX_640
            if abs(s - getattr(self, 'd405_scale', 1.0)) > 0.02:
                OIH.NEAR_HAND_PX = NEAR_HAND_PX_640 * s  # read there by yolo_hands
                self.get_logger().info(f'D405 at {msg.width}x{msg.height}: pixel numbers x{s:.2f} of 640x480 (hand window {OIH.NEAR_HAND_PX:.0f} px)')
            self.d405_scale = s

    def tf_at(self, link, stamp=None):
        """TF base -> link at the image time `stamp` (builtin_interfaces/Time), waiting up to TF_WAIT_S for it; the latest without a
        stamp, or when the one at the image time does not come (counted: 'TF latest, not image time').
        19/11 review (bag lab_voice_20261119_171304): the D405 was placed with the LATEST TF, and the arm's /tf came at 19 Hz (the driver's
        robot_state_publisher at its 20 Hz default, now at the joint state rate): with the arm at 0.25 m/s a pose 50-70 ms off the image
        is 1.3-1.8 cm, plus the rotation error times the object distance."""
        look = lambda t, wait=0.0: self.tf.lookup_transform('base', link, t, timeout=Duration(seconds=wait))  # noqa: E731
        if stamp is not None:
            t_img = Time.from_msg(stamp)
            try:
                return look(t_img).transform   # the TF around the image time is already there (always, with /tf at 250 Hz)
            except TransformException:
                pass
        try:
            latest = look(Time())
        except TransformException:
            return None                        # no robot TF at all (e.g. a perception-only replay): no waiting
        if stamp is None:
            return latest.transform
        # Wait for TF only when the image is just a little newer than the last TF; otherwise take the latest pose at once and
        # count it (never stall the detections).
        ahead = (t_img - Time.from_msg(latest.header.stamp, clock_type=t_img.clock_type)).nanoseconds * 1e-9
        if 0.0 < ahead <= TF_AHEAD_MAX_S:
            try:
                return look(t_img, TF_WAIT_S).transform
            except TransformException:
                pass
        self.skip['TF latest, not image time'] += 1
        return latest.transform

    def pose(self, cam, stamp=None):
        """camera -> base (R, t); the D405 from TF base -> its link at the image time `stamp` (the latest without it), None without TF."""
        if cam == 'camera':
            return self.R, self.t
        tf = self.tf_at(self.link, stamp)
        if tf is None:
            return None
        q, p = tf.rotation, tf.translation
        R_link = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        R, t = self.d405_on_link
        return R_link @ R, R_link @ t + np.array([p.x, p.y, p.z])

    def to_pixel(self, cam, p_cam):
        fx, fy, cx, cy = self.K[cam]
        return np.array([fx * p_cam[0] / p_cam[2] + cx, fy * p_cam[1] / p_cam[2] + cy])

    def in_d405(self, palm):
        """Active palm in the D405 image (10 % margin, 7-60 cm away)."""
        pose = self.pose('d405') if 'd405' in self.K else None
        if pose is None:
            return False
        p = pose[0].T @ (palm - pose[1])
        if not 0.07 < p[2] < 0.6:
            return False
        u, v = self.to_pixel('d405', p)
        w, h = 2 * self.K['d405'][2], 2 * self.K['d405'][3]
        return 0.1 * w <= u <= 0.9 * w and 0.1 * h <= v <= 0.9 * h

    def choose_camera(self, palm):
        """The detector on one camera: the D405 after SWITCH_FRAMES frames with the palm in its image,
        back to the main camera after SWITCH_FRAMES out."""
        # while it sees a hand with an object it stays on the D405, even if the palm of the D455 is wrong
        now = self.get_clock().now().nanoseconds * 1e-9
        want = ('d405' if self.gripper and (self.checking() or (palm is not None and self.in_d405(palm)) or now - self.d405_hand_t <= 0.5
                         or (self.cam == 'd405' and now - self.d405_any_hand_t <= 0.5))   # stays (never switches to it) while the D405 sees a hand
                else 'camera')
        self.switch_n = self.switch_n + 1 if want != self.cam else 0
        if self.switch_n >= SWITCH_FRAMES:
            self.cam, self.switch_n = want, 0
            self.get_logger().info(f'detector on {want} (palm in the D405 image {palm is not None and self.in_d405(palm)}, D405 hand with object '
                                   f'{now - self.d405_hand_t:.2f} s ago, D405 hand {now - self.d405_any_hand_t:.2f} s ago)')
        return self.cam

    @staticmethod
    def palm(state):
        p = state.palm_position
        return np.array([p.x, p.y, p.z])

    @staticmethod
    def velocity(state):
        v = state.palm_velocity
        v = np.array([v.x, v.y, v.z])
        return v if state.velocity_valid and np.isfinite(v).all() else np.zeros(3)

    def jump(self, palm, t):
        """Palm distance from where the reference hand should be now (constant velocity,
        at most 0.3 s ahead): a fast hand moves >JUMP_M between two detections, another
        hand does not follow the previous one's motion."""
        dt = 0.0 if self.t_ref is None else min(max(t - self.t_ref, 0.0), 0.3)
        return np.linalg.norm(palm - (self.palm_ref + self.vel_ref * dt))

    @classmethod
    def lateral(cls, state, c_base):
        """Distance of the object centroid from the hand's own plane (wrist -> fingers,
        palm normal): an object held in the hand lies across it, not beside it (table
        under a side palm, neighbouring objects). 0 if the hand axes are unknown."""
        n, u = state.palm_normal, state.palm_longitudinal
        side = np.cross([n.x, n.y, n.z], [u.x, u.y, u.z])
        norm = np.linalg.norm(side)
        return 0.0 if not norm > 0.5 else abs(float((c_base - cls.palm(state)) @ side) / norm)

    # ------------------------------------------------------------ detection
    def next_job(self, done):
        cam = self.cam
        # both_cameras: a new D405 frame first (side detection), then the active camera's
        if (self.both and cam != 'd405' and 'd405' in self.K and self.rgb['d405'] and self.rgb['d405'][-1] is not self._side_done
                and self.rgb['d405'][-1] is not done):
            cam = 'd405'
        if cam not in self.K or not self.rgb[cam] or self.rgb[cam][-1] is done:
            return None
        rgb = self.rgb[cam][-1]
        t = stamp(rgb)
        # Snapshots of the deques (other threads append while this one iterates).
        depth = next((d for d in reversed(tuple(self.depth[cam])) if abs(stamp(d) - t) < 1e-3), None)
        state = min(tuple(self.states), key=lambda s: abs(stamp(s) - t), default=None)
        # Why frames are skipped (logged with the rate); waits are retried, 'new' counts frames taken.
        first = rgb is not self._examined  # count each frame once, not each 5 ms retry
        self._examined = rgb
        if depth is None:
            self.skip['no depth yet'] += first
            return None
        if state is None or abs(stamp(state) - t) > self.max_dt:
            self.skip['no state within max_dt'] += first
            if state is not None and first:
                self.skip_dt.append(stamp(state) - t)
            return None
        return cam, rgb, depth.msg(), state

    def arms_agree(self):
        """replay_arm_gate: the simulated and the recorded tool within 6 cm and 20 deg."""
        if self.q_sim is None or self.q_bag is None:
            return False
        F = []
        for q in (self.q_sim, self.q_bag):
            x = np.zeros(self.gate_chain.n_joints)
            x[self.gate_cols] = q
            F.append(self.gate_chain.forward(x))
        ok = (float(np.linalg.norm(F[0][:3, 3] - F[1][:3, 3])) < 0.06
              and Rotation.from_matrix(F[0][:3, :3].T @ F[1][:3, :3]).magnitude() < np.radians(20.0))
        self.gate_n[0 if ok else 1] += 1
        return ok

    def worker(self):
        """20/11: an exception is logged and the loop starts again (it used to end the thread: no detection until a restart)."""
        while rclpy.ok() and not self.stopping.is_set():
            try:
                self.worker_loop()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'detection worker: {e!r} (the worker goes on)', throttle_duration_sec=2.0)
                time.sleep(0.01)

    def worker_loop(self):
        done = None
        while rclpy.ok() and not self.stopping.is_set():
            if self.d455 is not None and self.cam != 'camera':
                self.d455.poll()   # this node on the D405: the D455 part on its own D455 frames (at most its rate_hz)
            job = self.next_job(done)
            if job is None:
                time.sleep(0.005)
                continue
            cam, rgb, depth_msg, state = job
            side = self.both and cam == 'd405' and self.cam != 'd405'   # both_cameras: the D405 while hand_object is on the D455
            if side:
                self._side_done = rgb
            else:
                done = rgb
            rgb = rgb.msg()
            self.skip['frames taken'] += 1
            # the D405 no longer needs the tracker's palm of this frame: it sees the hand by itself (whole_image)
            whole = cam == 'd405' and self.detector_name == 'yolo'
            checking = whole and self.checking()
            if (self.cam != cam and not side) or not (state.position_valid or (whole and (self.last_palm is not None or checking))):
                self.skip['state invalid / switched'] += 1
                continue
            if checking:  # before the TF and the network: depth only, every frame
                d_ = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32) * (1e-3 if depth_msg.encoding == '16UC1' else 1.0)
                px = -1
                if self.grip_ref is not None and self.grip_ref.shape == d_.shape:
                    # 17/11: in 640x480 pixels whatever the D405 resolution (give_check_px is for 640x480)
                    px = int(np.count_nonzero((d_ > 0.04) & (d_ < 0.25) & ~self.grip_ref) / getattr(self, 'd405_scale', 1.0) ** 2)
                self.grip_px_pub.publish(Int32(data=px))
            if cam == 'd405' and self.arm_gate:
                agree = self.arms_agree()
                self.gated_pub.publish(Bool(data=not agree))   # 20/11: handover_manager, replay_d455_confirm
                if not agree:
                    self.skip['replay: D405 of another arm pose'] += 1
                    continue
            pose = self.pose(cam, rgb.header.stamp)   # 19/11: the D405 where it was when this frame was taken
            if pose is None:
                self.skip['no TF'] += 1
                continue
            R, t_cam = pose
            bgr = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
            depth = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32)
            if depth_msg.encoding == '16UC1':
                depth *= 1e-3
            # The latest state is taken at once and its palm moved to the image time with the palm velocity.
            palm_now = (self.palm(state) + self.velocity(state) * float(np.clip(stamp(rgb) - stamp(state), -0.15, 0.15))
                        if state.position_valid else self.last_palm)
            if palm_now is None:  # gripper check with no hand ever seen: a point 30 cm in front of the D405 (only places the crop)
                palm_now = R @ np.array([0.0, 0.0, 0.3]) + t_cam
            palm_cam = R.T @ (palm_now - t_cam)
            palm_px = self.to_pixel(cam, palm_cam)
            t0 = time.perf_counter()
            sh = None
            if cam == 'camera' and not side and self.d455 is not None:   # one inference on the part's zoomed crop, for both
                sh = self.d455.infer_zoomed(bgr, palm_px, rgb.header.stamp)
            observed, obj = self.detector(bgr, depth, palm_px, palm_cam[2], self.K[cam][0], keep=self.present,
                                          nearest=cam == 'd405', **({'palm_ok': bool(state.position_valid) and not checking}
                                                                    if whole else {}), **({'pre': sh.as_crop} if sh is not None else {}))
            self.ms.append(1e3 * (time.perf_counter() - t0))
            if sh is not None:
                self.shared.append(sh)
                self.d455.submit(rgb, state, bgr, depth)   # the part on this very frame, with the inference above
            if obj is not None and self.on_arm(obj, depth, cam, R, t_cam, palm_now, rgb.header.stamp) > ON_ARM:
                obj, self.n_arm = None, self.n_arm + 1
            if obj is not None:
                # whole image: the object is checked against the hand it touches, not against the tracker's palm
                hand_cam = None
                if whole and obj.get('hand_z'):
                    fx, fy, cx, cy = self.K[cam]
                    hand_cam = np.array([(obj['hand_px'][0] - cx) * obj['hand_z'] / fx,
                                         (obj['hand_px'][1] - cy) * obj['hand_z'] / fy, obj['hand_z']])
                obj = measure(obj, depth, self.K[cam], palm_cam[2] if hand_cam is None else hand_cam[2],
                              self.thin_objects, self.preserve_holes)
                c = obj['centroid']
                c_base = None if c is None else R @ c + t_cam
                if hand_cam is not None:
                    self.d405_hand_t = stamp(rgb)
                    far = c is not None and np.linalg.norm(c - hand_cam) > MAX_CENTROID_M
                else:
                    far = c is not None and (np.linalg.norm(c - palm_cam) > MAX_CENTROID_M
                                             or self.lateral(state, c_base) > MAX_LATERAL_M)
                if far:
                    obj = None
                else:
                    obj.update(palm_px=palm_px, palm=palm_now, cam=cam, stamp=rgb.header.stamp)
                    if c is not None:
                        obj['centroid'] = c_base
            if whole:
                best = getattr(self.detector, 'best_object', None)
                if best is not None:
                    fx, fy, cx, cy = self.K[cam]
                    pb = R @ np.array([(best[0] - cx) * best[2] / fx, (best[1] - cy) * best[2] / fy, best[2]]) + t_cam
                    po = PointStamped()
                    po.header = rgb.header
                    po.point.x, po.point.y, po.point.z = map(float, pb)
                    self.object_pub.publish(po)
                # The finger boxes inside the printed mount's fingers.
                grey = bgr[2:16, 560:610].mean(), bgr[456:476, 570:630].mean()
                if self.publish_fingers:
                    self.fingers_pub.publish(Bool(data=bool(max(grey) < 45.0)))
                # A hand seen by the D405, with or without an object, keeps the detections on the D405.
                if observed:   # (its own time: d405_hand_t also lets the palm jump, only for a hand holding the object)
                    self.d405_any_hand_t = stamp(rgb)
                if not (checking and not observed):  # the object in the gripper is not "an object with no hand" for the hold score
                    self.hold_pub.publish(Int8(data=1 if obj is not None else 2 if observed else
                                               3 if getattr(self.detector, 'saw_object', False) else 0))
                # 10/12/2026 (the user: "show me what the D405 sees, the object's segmentation in green, live"): the object's mask of
                # this D405 frame (quarter size, mono8, the frame's stamp; empty when no object) for tools/fr3_twin/vista_d405.py
                om = np.zeros((rgb.height // 2, rgb.width // 2), np.uint8)
                if obj is not None and obj.get('mask') is not None:
                    om = (obj['mask'][::2, ::2] & ~obj.get('hand', np.zeros_like(obj['mask']))[::2, ::2]).astype(np.uint8) * 255
                mo = self.bridge.cv2_to_imgmsg(om, 'mono8')
                mo.header = rgb.header
                self.obj_mask_pub.publish(mo)
                hands = getattr(self.detector, 'hands_mask', None)
                if hands is not None:
                    m = self.bridge.cv2_to_imgmsg(hands[::2, ::2].astype(np.uint8) * 255, 'mono8')
                    m.header = rgb.header
                    self.hands_pub.publish(m)
            if side:
                continue   # the D405 topics only: hand_object (and its confirm / release) from the active camera
            self.update(stamp(rgb), palm_now, self.velocity(state), observed, obj)

    def on_arm(self, obj, depth, cam, R, t_cam, palm, stamp=None):
        """Fraction of the object pixels inside the arm capsules, only when the arm is between the camera and the palm (a hand
        behind the robot "holds" the link in front of it). The gripper is left out. 0 without TF."""
        tfs = [self.tf_at(link, stamp) for link in ARM_LINKS]   # 19/11: the arm where it was at the image time
        if any(tf is None for tf in tfs):
            return 0.0
        joints = np.array([[tf.translation.x, tf.translation.y, tf.translation.z] for tf in tfs])
        a, ab = joints[:-1], np.diff(joints, axis=0)
        dist = lambda p: np.linalg.norm(p[:, None] - (a + np.clip(np.einsum('nkd,kd->nk', p[:, None] - a, ab) / np.maximum(
            (ab * ab).sum(1), 1e-9), 0.0, 1.0)[..., None] * ab), axis=2).min(1)
        length = np.linalg.norm(palm - t_cam)
        sight = t_cam + np.linspace(0.0, max(length - 0.05, 0.0), 60)[:, None] * (palm - t_cam) / max(length, 1e-9)
        if not (dist(sight) < ARM_R).any():
            return 0.0
        v, u = np.nonzero(obj['mask'] & ~obj['hand'])
        z = depth[v, u]
        step = max(1, int(np.sum(z > 0.1)) // 400)
        u, v, z = u[z > 0.1][::step], v[z > 0.1][::step], z[z > 0.1][::step]
        if len(z) < 20:
            return 0.0
        fx, fy, cx, cy = self.K[cam]
        p = np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z]) @ R.T + t_cam
        return float(np.mean(dist(p) < ARM_R))

    def update(self, t, palm, velocity, observed, obj):
        # Same hand = continuous palm, not the LEFT/RIGHT label (it flips).
        with self.lock:
            # A D405 that sees the hand knows it is the same one: a D455 palm jump must not forget the object.
            if self.palm_ref is not None and self.jump(palm, t) > JUMP_M and t - self.d405_hand_t > 0.5:
                self.reset()
            self.palm_ref, self.vel_ref, self.t_ref = palm, velocity, t
            if not observed:
                return
            self.observed = t
            if obj is not None:
                self.pos, self.neg, self.obj, self.seen = self.pos + 1, 0, obj, t
            else:
                self.pos, self.neg = 0, self.neg + 1
            if self.pos >= self.confirm:
                self.present = True
            if self.neg >= self.release and (self.seen is None or t - self.seen >= self.release_s):
                self.present = False

    # ------------------------------------------------------------ output
    def on_state(self, state):
        self.states.append(state)
        t = stamp(state)
        out = HandObjectState(header=state.header, physical_hand=state.physical_hand)
        out.object_centroid_3d.x = out.object_centroid_3d.y = out.object_centroid_3d.z = float('nan')
        out.object_age = float('inf')
        if state.position_valid:
            self.last_palm = self.palm(state)
            self.choose_camera(self.last_palm)  # every frame (SWITCH_FRAMES = 0.1 s), not every detection
        elif self.checking():  # no hand: the D405 all the same, for the object in the gripper
            self.choose_camera(self.last_palm)
        palm = self.last_palm  # short tracking gaps: keep the last palm
        with self.lock:
            out.valid = bool(palm is not None and self.palm_ref is not None
                             and (self.jump(palm, t) <= JUMP_M or t - self.d405_hand_t <= 0.5)
                             # The D405 frame may be newer or older than the hand state (it depends on the load): either order counts.
                             and observation_fresh(t, self.observed, self.hold_s))
            out.object_present = bool(out.valid and self.present and self.obj is not None)
            if self.seen is not None:
                out.object_age = float(max(0.0, t - self.seen))
            pose = self.pose(self.obj['cam']) if out.object_present else None
            if pose is not None and self.obj['cam'] in self.K:
                o = self.obj
                out.gripper_camera = o['cam'] == 'd405'
                dpx = self.to_pixel(o['cam'], pose[0].T @ (palm - pose[1])) - o['palm_px']
                out.object_confidence = o['score']
                out.bbox_px = (o['bbox'] + np.tile(dpx, 2)).tolist()
                out.contour_px = outline_px(o, dpx, self.multi_piece)
                out.detection_stamp = o['stamp']
                out.detection_contour_px = outline_px(o, 0.0, self.multi_piece)
                out.dimensions.x, out.dimensions.y, out.dimensions.z = map(float, o['dims'])
                if o['centroid'] is not None:
                    c = o['centroid'] + palm - o['palm']
                    out.object_centroid_3d.x, out.object_centroid_3d.y, out.object_centroid_3d.z = map(float, c)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    from franka_thales_experiments.utils import quiet_shutdown
    quiet_shutdown.install()
    node = Grasp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if quiet_shutdown.still_running():  # otherwise a shutdown race (context closing at the Ctrl-C)
            raise
    finally:
        # stop CUDA work before interpreter teardown (else segfault + core dump)
        node.stopping.set()
        node.thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
