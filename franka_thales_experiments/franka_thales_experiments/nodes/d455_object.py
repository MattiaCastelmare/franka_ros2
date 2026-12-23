"""d455_object: the object in the hand seen by the fixed D455 -> /handover/d455_object (HandObjectState).

Where the D405 does not see the hand (arm at HOME, hand out of its image). Each D455 frame (at most rate_hz): YOLO
(hand_free / hand_holding / held_object) on a crop around the D455 palm, then D455Evidence: present only if seen
with a holding hand in most of the last frames and moving with the palm. Position: the mask centre at the aligned
D455 depth, else at the palm depth along that ray. handover_manager uses it to start and as "held" off the D405.

28/11/2026 (the user: "running YOLO twice on the same camera makes no sense, make one node of the two"): a PART of the
object_in_hand node (D455Part), no longer a node or a process of its own. Same code, subscriptions and topics; its parameters
from config/params/d455_object.yaml declared on object_in_hand as d455.<name>. On the D455 the two share ONE inference:
object_in_hand's worker runs the network on this part's zoomed crop (infer_zoomed), uses it for its own logic in its own crop's
coordinates (utils/shared_inference.py) and submits the frame here, where this part's post-processing (gripper mask, evidence)
runs right after, in the same thread (in a thread of its own it slowed object_in_hand: GIL). While object_in_hand is on the
D405, poll() runs this part's network on its own D455 frames, in object_in_hand's worker. So there is only one thread (two in one Python process slowed each
other 5-10x on 27/11). Both logics stay as they were: the 8 replays of 28/11 showed that each alone loses grasps the two
together make.

23/12/2026 (FR3 lab: 21 Hz on the D455 against the KUKA's 56): the part can also run in a process of its own again, as on the final KUKA
(D455Object, handover.launch.py d455_process:=true). In object_in_hand it shares one thread with the D405, stops while the D405 sees the
object and is held at rate_hz (30 Hz on a 60 Hz camera: every third frame). On the images of the real run 190023: 19 -> 60 Hz, every
frame, the object seen 1.3 s earlier, the D405 as before."""
import threading
import time

import numpy as np
import rclpy
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Int8, String

from franka_thales_msgs.msg import HandObjectState, HandState
from franka_thales_experiments.utils.object_detection import YOLO_WEIGHTS
from franka_thales_experiments.utils.d455_evidence import HAND_HOLDING, D455Evidence, detect, hand_extent_3d
from franka_thales_experiments.utils.params import yaml_params


class D455Part:
    """The D455 object detector hosted by a node (object_in_hand): ROS I/O on the host, poll() from the host's worker."""

    def __init__(self, host):
        self.host = host
        self.get_logger, self.create_subscription, self.create_publisher, self.create_timer = (
            host.get_logger, host.create_subscription, host.create_publisher, host.create_timer)
        par = yaml_params(host, 'd455_object', prefix='d455.')
        self.rate = float(par('rate_hz'))  # 9/11 lab: 15 -> 30 Hz (18 ms per frame on the laptop GPU)
        self.zoom = float(par('zoom'))
        # zoom2 > 0: a second crop zoom2 times smaller and an object score from obj_score (more frames with the object, no
        # empty-hand false positive in the bags). Off by default.
        self.zoom2 = float(par('zoom2'))
        self.obj_score = float(par('obj_score'))
        ns = str(par('camera_namespace'))
        from franka_thales_experiments.utils.yolo_hands import YoloHands
        # The TensorRT FP16 engine next to the .pt (5-6 vs 11-12 ms).
        weights = str(par('yolo_weights', YOLO_WEIGHTS))
        engine = os.path.splitext(weights)[0] + '.engine'
        self.yolo = None
        # An engine built for the crop itself (<weights>_480x640.engine): same results as the .pt in 99 % of frames, 5.4 vs 9.2 ms.
        engine480 = os.path.splitext(weights)[0] + '_480x640.engine'
        if weights.endswith('.pt') and bool(par('yolo_tensorrt_480')) and os.path.exists(engine480):
            try:
                self.yolo = YoloHands(engine480, imgsz=(480, 640))
                self.get_logger().info(f'YOLO: TensorRT engine {engine480}')
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn(f'YOLO TensorRT 480x640 engine not usable ({error}): the .pt')
        # off by default: the engine is built for 384x640 and this node feeds zoomed crops (11/11 lab, false objects after the switch)
        if self.yolo is None and weights.endswith('.pt') and bool(par('yolo_tensorrt')) and os.path.exists(engine):
            try:
                self.yolo = YoloHands(engine, imgsz=(384, 640))
            except Exception as error:  # noqa: BLE001
                self.get_logger().warn(f'YOLO TensorRT engine not usable ({error}): the .pt')
        if self.yolo is None:
            self.yolo = YoloHands(weights)
        self.ev = D455Evidence(obj_score=self.obj_score)
        ext = yaml.safe_load(open(get_package_share_directory('franka_thales_experiments') + '/config/camera_extrinsics.yaml'))
        t, q = ext['translation'], ext['rotation']
        self.R = Rotation.from_quat([q['x'], q['y'], q['z'], q['w']]).as_matrix()  # camera -> base
        self.t = np.array([t['x'], t['y'], t['z']])
        self.K = self.depth = self.rgb = self.state = None
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.create_subscription(CameraInfo, ns + 'color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, ns + 'color/image_raw', lambda m: setattr(self, 'rgb', m), qos_profile_sensor_data, raw=True)
        self.create_subscription(Image, ns + 'aligned_depth_to_color/image_raw', lambda m: setattr(self, 'depth', m),
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(HandState, '/handover/hand_state', lambda m: setattr(self, 'state', m), 10)
        # The robot's gripper and what hangs from it are painted out of the image (around the follow's TCP target,
        # mask_radius_m), unless the palm is right at the gripper.
        self.mask_r = float(par('mask_radius_m'))
        self.mask_below = float(par('mask_below_m'))  # an object in the gripper hangs down to ~this under the TCP
        self.mask_keep = float(par('mask_off_palm_m'))
        # Depth check where object and hand masks touch: the object at most depth_behind_m farther from the D455 than the
        # hand and depth_front_m nearer (an open hand over objects on the cabinet is not "holding"). 0 = off.
        self.depth_behind = float(par('depth_behind_m'))
        self.depth_front = float(par('depth_front_m'))
        # ... and the whole object mask at most depth_whole_m behind the hand (off by default).
        self.depth_whole = float(par('depth_whole_m'))   # off: on the D455 the object mask takes in the background (real starts: contact 0..+0.09 m, whole +0.30..+0.51 m)
        self.n_depth_veto, self.veto_dz = 0, []
        self.tcp, self.tcp_t = None, -1e9
        self.create_subscription(PoseStamped, '/handover/tcp_target', self.on_tcp, 1)
        # The capsule under the TCP is masked only while the gripper holds an object (a give); else only the gripper body.
        self.gstate, self.gstate_t = '', -1e9
        # During the gripper check after a grasp: a held_object mostly inside the region under the TCP (mask_below_m) ->
        # /handover/d455_gripper_object 1, else 0.
        self.check_t = -1e9
        self.create_subscription(Bool, '/handover/gripper_check', self.on_check, 5)
        self.gripper_pub = self.create_publisher(Int8, '/handover/d455_gripper_object', 5)
        self.create_subscription(String, '/handover/gripper_state', lambda m: (setattr(self, 'gstate', m.data), setattr(self, 'gstate_t', time.monotonic())), 10)
        self.mask_above = float(par('mask_above_m'))   # the gripper body over the TCP (pad point)
        self.mask_claws = float(par('mask_claws_m'))   # the claws under it, gripper empty
        # the capsule radius with the gripper empty: its body only (185556 offline with 8 cm: still 6 banana / 11 tape frames dropped)
        self.mask_r_empty = float(par('mask_radius_empty_m'))
        # D455_DUMP: every positive crop saved (at most 2 per second) for the run report.
        self.dump = os.environ.get('D455_DUMP', '')
        self.dump_t = 0.0
        if self.dump:
            os.makedirs(self.dump, exist_ok=True)
        # Skipped while the D405 has seen the hand with the object within d405_skip_s: the GPU goes to the D405 path.
        self.d405_skip = float(par('d405_skip_s'))
        self.d405_obj_t, self.skipped = -1e9, 0
        self.create_subscription(Int8, '/handover/d405_hold', self.on_d405_hold, 10)  # 1: the D405 sees the hand holding the object
        self.pub = self.create_publisher(HandObjectState, '/handover/d455_object', 10)
        # as /handover/d405_hold: 1 object in the hand, 2 the hand seen empty (hand_free, nothing touching it, 2 of the last 4 frames), 0 nothing to say
        self.hold_pub = self.create_publisher(Int8, '/handover/d455_hold', 10)
        # Look trigger: hand_holding >= look_holding in look consecutive D455 frames (found 96 % of real grasps, 0 of 36
        # false looks with the area filter); only a look: the D405 confirms before anything else. 0 = off.
        self.look_holding = float(par('look_holding'))
        # The holding frames need look_area_cm2 of hand surface at the palm in 3D (forearm cut off): an open palm called
        # holding has less. 0 = off; frames without depth do not count.
        self.look_area = float(par('look_area_cm2'))
        self.hold_run = 0
        self.look_pub = self.create_publisher(Int8, '/handover/d455_holding_run', 10)
        self.n, self.n_pos, self.ms = 0, 0, []
        self.done, self.next_t = None, 0.0   # poll() / submit(): the last frame taken, the earliest start of the next (rate_hz)
        self.create_timer(5.0, self.log)
        self.get_logger().info(f'd455_object ready on {ns}, zoom {self.zoom}' + (f' + {self.zoom2}' if self.zoom2 > 0 else '')
                               + f', object score {self.obj_score}, {self.rate} Hz')

    def on_d405_hold(self, m):
        # The network runs on the D455 until the D405 sees the hand WITH the object, then only on the D405.
        if int(m.data) == 1:
            self.d405_obj_t = time.monotonic()

    def on_check(self, m):
        if m.data:
            self.check_t = time.monotonic()

    def gripper_look(self, bgr):
        """The object hanging from the gripper in the D455 image (see on_check): 1 / 0, or None without the TCP."""
        if self.tcp is None or time.monotonic() - self.tcp_t > 0.5:
            return None
        import cv2
        a, b = self.tcp + np.array([0.0, 0.0, 0.02]), self.tcp - np.array([0.0, 0.0, self.mask_below])
        fx, fy, cx, cy = self.K
        pts = []
        for q in np.linspace(0.0, 1.0, 6):
            c = self.R.T @ (a + q * (b - a) - self.t)
            if c[2] <= 0.1:
                return None
            pts.append((fx * c[0] / c[2] + cx, fy * c[1] / c[2] + cy, fx * self.mask_r / c[2]))
        reg = np.zeros(bgr.shape[:2], np.uint8)
        for u, v, r in pts:
            cv2.circle(reg, (int(u), int(v)), int(r), 255, -1)
        for (u0, v0, r0), (u1, v1, _) in zip(pts[:-1], pts[1:]):
            cv2.line(reg, (int(u0), int(v0)), (int(u1), int(v1)), 255, int(2 * r0))
        u0, v0 = np.mean([p[0] for p in pts]), np.mean([p[1] for p in pts])
        H, W = bgr.shape[:2]
        zoom = self.zoom * 1280.0 / W
        cw, ch = int(640 / zoom), int(480 / zoom)
        x0, y0 = int(np.clip(u0 - cw / 2, 0, W - cw)), int(np.clip(v0 - ch / 2, 0, H - ch))
        crop = cv2.resize(bgr[y0:y0 + ch, x0:x0 + cw], (640, 480))
        cls, _, masks, score = self.yolo.infer(np.ascontiguousarray(crop), 0.3)
        regc = cv2.resize(reg[y0:y0 + ch, x0:x0 + cw], (640, 480), interpolation=cv2.INTER_NEAREST) > 0
        for j in np.flatnonzero(cls == 2):
            area = int(masks[j].sum())
            if area > 50 and (masks[j] & regc).sum() >= 0.5 * area:
                return 1
        return 0

    def on_tcp(self, m):
        self.tcp = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        self.tcp_t = time.monotonic()

    def mask_gripper(self, bgr, palm):
        """The region of the gripper and of what hangs from it (a capsule from the TCP to mask_below under it): a bool mask of the image, or
        None. 13/11: no longer painted (the grey shape was detected as an object): detect() drops the objects lying in it."""
        if self.tcp is None or time.monotonic() - self.tcp_t > 0.5:
            return None
        holding = self.gstate == 'holding' and time.monotonic() - self.gstate_t < 1.0
        if holding:   # the object in the gripper hangs under it
            a, b = self.tcp, self.tcp - np.array([0.0, 0.0, self.mask_below])
        else:         # the gripper itself only: its body over the TCP and the claws, never down to the hand followed 15 cm under it
            a, b = self.tcp + np.array([0.0, 0.0, self.mask_above]), self.tcp - np.array([0.0, 0.0, self.mask_claws])
        # the palm at the gripper (closer than mask_off_palm_m to the capsule): no mask, the hand would go with it
        s = float(np.clip(np.dot(palm - a, b - a) / max(np.dot(b - a, b - a), 1e-9), 0.0, 1.0))
        if float(np.linalg.norm(palm - (a + s * (b - a)))) < self.mask_keep:
            return None
        fx, fy, cx, cy = self.K
        pts = []
        for q in np.linspace(0.0, 1.0, 6):
            c = self.R.T @ (a + q * (b - a) - self.t)
            if c[2] <= 0.1:
                return None
            pts.append((fx * c[0] / c[2] + cx, fy * c[1] / c[2] + cy, fx * (self.mask_r if holding else getattr(self, 'mask_r_empty', self.mask_r)) / c[2]))
        import cv2
        m = np.zeros(bgr.shape[:2], np.uint8)
        for u, v, r in pts:
            cv2.circle(m, (int(u), int(v)), int(r), 255, -1)
        for (u0, v0, r0), (u1, v1, _) in zip(pts[:-1], pts[1:]):
            cv2.line(m, (int(u0), int(v0)), (int(u1), int(v1)), 255, int(2 * r0))
        return m > 0

    def save_positive(self, bgr, uv, det, masked):
        import cv2
        now = time.monotonic()
        if not self.dump or now - self.dump_t < 0.5:
            return
        self.dump_t = now
        u, v = int(uv[0]), int(uv[1])
        crop = bgr[max(0, v - 160):v + 160, max(0, u - 220):u + 220].copy()
        cv2.drawMarker(crop, (u - max(0, u - 220), v - max(0, v - 160)), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
        if np.isfinite(det[4]):
            cv2.circle(crop, (int(det[4]) - max(0, u - 220), int(det[5]) - max(0, v - 160)), 8, (0, 0, 255), 2)
        txt = f'hand cls {det[0]} {det[1]:.2f} touch {det[3]} obj {det[6]:.2f} mask {masked}'
        cv2.putText(crop, txt, (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imwrite(os.path.join(self.dump, f'{time.time():.2f}.jpg'), crop, [cv2.IMWRITE_JPEG_QUALITY, 80])

    def on_info(self, m):
        self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def pre_for(self, stamp):
        """The inference the host already ran on the frame of this stamp (shared mode), as a callable for detect(pre=...)."""
        for s in reversed(getattr(self.host, 'shared', ())):
            if s.stamp.sec == stamp.sec and s.stamp.nanosec == stamp.nanosec:
                return s.as_crop
        return None

    def infer_zoomed(self, bgr, palm_px, stamp):
        """One inference on this part's zoomed crop around palm_px (the crop of detect), as a SharedInference, or None."""
        import cv2
        from franka_thales_experiments.utils.d455_evidence import CROP
        from franka_thales_experiments.utils.shared_inference import SharedInference
        H, W = bgr.shape[:2]
        u, v = palm_px
        zoom = self.zoom * 1280.0 / W if W != 1280 else self.zoom
        cw, ch = int(CROP[0] / zoom), int(CROP[1] / zoom)
        if not (0 <= u < W and 0 <= v < H):
            return None
        x0, y0 = int(np.clip(u - cw / 2, 0, W - cw)), int(np.clip(v - ch / 2, 0, H - ch))
        crop = np.ascontiguousarray(cv2.resize(bgr[y0:y0 + ch, x0:x0 + cw], CROP, interpolation=cv2.INTER_LINEAR))
        cls, box, masks, score = self.yolo.infer(crop, 0.25)
        return SharedInference(stamp, cls, box, masks, score, (x0, y0, x0 + cw, y0 + ch), CROP)

    def submit(self, img, st, bgr, depth):
        """The host's D455 frame (Image), its BGR and aligned depth [m] already converted, with the inference the host ran on it
        (pre_for): processed here, in the host's worker, at most rate_hz and not while the D405 sees the hand with the object (as
        poll). 28/11: in a thread of its own the post-processing slowed the host (GIL: 29 instead of ~40 detections/s): kept in line."""
        now = time.perf_counter()
        if now < self.next_t:
            return
        if time.monotonic() - self.d405_obj_t <= self.d405_skip:
            self.skipped += 1
            return
        try:
            self.process(img, self.state if self.state is not None else st, bgr=bgr, depth=depth)
        except Exception as e:  # noqa: BLE001
            if not rclpy.ok():
                return
            self.get_logger().error(f'D455 frame skipped: {type(e).__name__}: {e}', throttle_duration_sec=5.0)
            return
        self.ms.append(1e3 * (time.perf_counter() - now))
        self.next_t = now + 1.0 / self.rate

    def poll(self):
        """One step of the former worker thread, from the host's detection worker: the newest D455 frame, at most rate_hz, none
        while the D405 sees the hand with the object (d405_skip_s). Returns at once when there is nothing to do."""
        if time.perf_counter() < self.next_t:
            return
        raw, st = self.rgb, self.state
        if raw is None or raw is self.done or st is None or self.K is None:
            return
        self.done = raw
        if time.monotonic() - self.d405_obj_t <= self.d405_skip:
            self.skipped += 1
            return
        t0 = time.perf_counter()
        try:
            self.process(deserialize_message(raw, Image), st)
        except Exception as e:  # 13/11 (self-test): at the Ctrl-C the publisher dies under this thread -> a traceback in the log
            if not rclpy.ok():
                return
            self.get_logger().error(f'D455 frame skipped: {type(e).__name__}: {e}', throttle_duration_sec=5.0)
            return
        self.ms.append(1e3 * (time.perf_counter() - t0))
        self.next_t = t0 + 1.0 / self.rate

    def process(self, img, st, bgr=None, depth=None):
        """bgr, depth (28/11): the image and its aligned depth [m] already converted by the host (no second conversion)."""
        if time.monotonic() - self.check_t <= 0.5:   # 19/11: the gripper check after a grasp (gripper_look)
            try:
                g = self.gripper_look(bgr if bgr is not None else self.bridge.imgmsg_to_cv2(img, 'bgr8'))
                if g is not None:
                    self.gripper_pub.publish(Int8(data=g))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'gripper look: {e}', throttle_duration_sec=5.0)
        out = HandObjectState()
        out.header = img.header
        out.header.frame_id = 'base'
        out.gripper_camera = False
        p = st.palm_position
        palm = np.array([p.x, p.y, p.z])
        t_img = img.header.stamp.sec + 1e-9 * img.header.stamp.nanosec
        t_st = st.header.stamp.sec + 1e-9 * st.header.stamp.nanosec
        if not (st.position_valid and np.isfinite(palm).all() and abs(t_img - t_st) < 0.3):
            out.valid = False
            self.pub.publish(out)
            return
        fx, fy, cx, cy = self.K
        pc = self.R.T @ (palm - self.t)
        if pc[2] <= 0.1:
            return
        u, v = fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy
        if bgr is None:
            bgr = self.bridge.imgmsg_to_cv2(img, 'bgr8')
        if not (0 <= u < bgr.shape[1] and 0 <= v < bgr.shape[0]):
            return
        excl = self.mask_gripper(bgr, palm)
        masked = 0 if excl is None else int(excl.sum())
        dimg = None
        if depth is not None and self.depth_behind > 0.0 and depth.shape[:2] == bgr.shape[:2]:
            dimg = depth   # the host's depth of this very frame
        elif self.depth is not None and self.depth_behind > 0.0:
            try:
                dmsg = deserialize_message(self.depth, Image)
                dimg = self.bridge.imgmsg_to_cv2(dmsg).astype(np.float32)
                if dmsg.encoding == '16UC1':
                    dimg *= 1e-3
                if dimg.shape[:2] != bgr.shape[:2]:
                    dimg = None   # not aligned to this colour image: no depth test
            except Exception:
                dimg = None
        info = {}
        det = self.depth_gate(detect(self.yolo, bgr, (u, v), zoom=self.zoom, exclude=excl, depth=dimg, info=info,
                                     pre=self.pre_for(img.header.stamp)))
        if self.zoom2 > 0.0 and not self.ev.positive(det):   # the second, closer crop only when the first one has no object
            info2 = {}
            det2 = self.depth_gate(detect(self.yolo, bgr, (u, v), zoom=self.zoom2, exclude=excl, depth=dimg, info=info2))
            if self.ev.positive(det2):
                det, info = det2, info2
        held = self.ev.update(t_img, (u, v), det)
        if self.look_holding > 0.0:
            ok = det[0] == HAND_HOLDING and det[1] >= self.look_holding
            if ok and self.look_area > 0.0:
                lg = st.palm_longitudinal
                ext = hand_extent_3d(dimg, self.K, self.R, self.t, palm, (lg.x, lg.y, lg.z), area_only=True) if dimg is not None else None
                ok = ext is not None and ext['area'] >= self.look_area
            self.hold_run = min(100, self.hold_run + 1) if ok else 0
            self.look_pub.publish(Int8(data=self.hold_run))
        if held:
            self.save_positive(bgr, (u, v), det, masked)
        self.hold_pub.publish(Int8(data=self.ev.status()))
        self.n += 1
        self.n_pos += int(held)
        out.valid = True
        out.object_present = bool(held)
        if held and info.get('contours') and det[3]:   # 19/11: the outline for the D455 view (pieces separated by -1, -1)
            flat = []
            for c in info['contours']:
                flat += c.ravel().tolist() + [-1, -1]
            out.contour_px = flat
            out.detection_contour_px = flat
        if held and np.isfinite(det[4]):
            z = pc[2]
            dm = self.depth
            if dimg is not None:
                d = dimg
                iu, iv = int(det[4]), int(det[5])
                if 0 <= iv < d.shape[0] and 0 <= iu < d.shape[1]:
                    w = d[max(0, iv - 3):iv + 4, max(0, iu - 3):iu + 4]
                    w = w[(w > 0.2) & (w < 3.0)]
                    if w.size and abs(float(np.median(w)) - pc[2]) < 0.25:  # the object is in the hand: near the palm depth
                        z = float(np.median(w))
            elif dm is not None:
                dmsg = deserialize_message(dm, Image)
                d = self.bridge.imgmsg_to_cv2(dmsg).astype(np.float32)
                if dmsg.encoding == '16UC1':
                    d *= 1e-3
                iu, iv = int(det[4]), int(det[5])
                if 0 <= iv < d.shape[0] and 0 <= iu < d.shape[1]:
                    w = d[max(0, iv - 3):iv + 4, max(0, iu - 3):iu + 4]
                    w = w[(w > 0.2) & (w < 3.0)]
                    if w.size and abs(float(np.median(w)) - pc[2]) < 0.25:  # the object is in the hand: near the palm depth
                        z = float(np.median(w))
            c = self.R @ (np.array([(det[4] - cx) / fx, (det[5] - cy) / fy, 1.0]) * z) + self.t
            out.object_centroid_3d.x, out.object_centroid_3d.y, out.object_centroid_3d.z = map(float, c)
        self.pub.publish(out)

    def depth_gate(self, det):
        """The object touching the hand in the image but far from it in depth (lying behind / under it): no object (see depth_behind_m)."""
        if len(det) > 8 and det[3] and ((np.isfinite(det[8]) and (det[8] > self.depth_behind or det[8] < -self.depth_front))
                                        or (self.depth_whole > 0.0 and np.isfinite(det[7]) and det[7] > self.depth_whole)):
            self.n_depth_veto += 1
            self.veto_dz.append((float(det[7]), float(det[8])))
            return (det[0], det[1], det[2], 0, np.nan, np.nan, 0.0)
        return det[:7]

    def log(self):
        if self.ms:
            self.get_logger().info(f'{self.n} D455 frames, object in the hand in {self.n_pos}, {np.median(self.ms):.0f} ms per frame, '
                                   f'{self.skipped} skipped (D405 sees hand + object), {self.n_depth_veto} objects far from the hand in depth'
                                   + (f' (object - hand median {np.nanmedian([v[0] for v in self.veto_dz]):+.2f} m, at the contact '
                                      f'{np.nanmedian([v[1] for v in self.veto_dz]):+.2f} m)' if self.veto_dz else ''))
            self.n_depth_veto, self.veto_dz = 0, []
            self.n, self.n_pos, self.ms = 0, 0, []
        self.skipped = 0



class D455Object(Node):
    """D455Part in a node and a process of its own (23/12/2026): its parameters under d455., every D455 frame, never paused."""

    def __init__(self):
        super().__init__('d455_object')
        self.shared = ()   # no inference shared with object_in_hand
        self.stopping = threading.Event()
        self.part = D455Part(self)
        self.thread = threading.Thread(target=self.worker, daemon=True)
        self.thread.start()

    def worker(self):
        while rclpy.ok() and not self.stopping.is_set():
            last = self.part.done
            self.part.poll()
            if self.part.done is last:   # nothing new
                time.sleep(0.001)


def main(args=None):
    rclpy.init(args=args)
    from franka_thales_experiments.utils import quiet_shutdown
    quiet_shutdown.install()
    node = D455Object()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if quiet_shutdown.still_running():
            raise
    finally:
        node.stopping.set()   # the CUDA work ends before the interpreter does
        node.thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
