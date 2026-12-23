"""The two camera views of the lab run on the left half of the screen (9/11, the user): D455 hand view top-left, D405 gripper view bottom-left.
12/11 (the user: "the views must show the tracking and whether it recognises the object, as on the Franka, a bit lighter"):
  - the tracker's debug images (hand skeleton and palm), with the outline of the object in the hand (/handover/hand_object, on the camera
    that saw it) and a status bar: phase of the robot, object for the D455, object for the D405 (held / empty hand / object alone), armed
    gripper, gesture;
  - from the Franka hand_visualizer, drawn here on the shown image (no republished images, so much lighter): palm (yellow cross),
    robot target (orange circle) and the line between them on the D455 with distance and hand speed; the chosen grasp on the D405
    (pad point and claws direction, through the D405 calibration and the TF base -> flange);
  - lighter than before (one core and more): images kept serialized and decoded only when shown, at most SHOW_HZ per view.
FR3 copy (22/12/2026, the user: "exactly as the KUKA"): the same three windows; what changes is the robot: base / fr3_link8, the tool = the
Franka Hand's TCP (10.34 cm under the flange, drawn also without the hand) with the fingers along its y, the gripper state open / closed,
FR3_D405_EXTRINSICS = another D405 mount (as the nodes), the tool from TF, no replayed-bag arm.
Without the Franka Hand (NOGRIPPER=1, scripts/fake_franka_hand.py publishing): the simulated hand drawn on the D455 view, on the real
flange, its fingers at the fake hand's width; keys in a window: o = open, c = close, z = the enlarged view (the fake hand only, never a real gripper).
lab_views.py [screen_w screen_h]"""
import os
# 26/11: numpy's BLAS spun 3 threads at 100 % each (3.4 cores for the views, health check "PC CPU" FAIL): the views' small matrix
# products need one thread; set before numpy is imported
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.parameter
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped, PoseStamped
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, Int8, String
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

try:
    from franka_thales_msgs.msg import GraspPose, HandObjectState, HandState
except ImportError:  # the views still work without the package: no outline, no object status
    GraspPose = HandObjectState = HandState = None
try:
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from tf2_ros import Buffer, TransformListener

    def _extr(name):
        path = get_package_share_directory('franka_thales_experiments') + f'/config/{name}.yaml'
        if name == 'd405_extrinsics' and os.environ.get('FR3_D405_EXTRINSICS'):
            path = os.environ['FR3_D405_EXTRINSICS']
        e = yaml.safe_load(open(path))
        return (e['parent_frame'], Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(),
                np.array([e['translation'][k] for k in 'xyz']))
    D455_EXT, D405_EXT = _extr('camera_extrinsics'), _extr('d405_extrinsics')
except Exception:  # noqa: BLE001  no package share: no projections
    D455_EXT = D405_EXT = None

W, H = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (1920, 1080)
SHOW_HZ = 15.0
# 23/12 (the user: "the same things as the KUKA's D455 view, no fake flange"): the simulated hand, its enlarged view and its writings only with
# VIEW_FAKE_HAND=1; without them the point of the view is the flange, 'flange'
SHOW_FAKE_HAND = os.environ.get('VIEW_FAKE_HAND', '0') == '1'
TCP_Z, FINGERS_Z, FINGER_Y = 0.1034, 0.1124, 0.04   # Franka Hand on fr3_link8: TCP, finger tips (m), half opening
R_HAND = Rotation.from_euler('z', -45, degrees=True).as_matrix()   # fr3_link8 -> fr3_hand
TOPICS = [('D455 hand', '/handover/hand_debug_image_raw', 0), ('D405 gripper', '/handover/gripper_debug_image_raw', H // 2)]
# 26/11 (the user: "with lab_voice also the view of obstacle_distance"): its overlay (the D455 aligned depth, the robot mask in black with
# its outline, the capsules in green, the control points in orange, the nearest obstacle in red and its distance), bottom-right quarter;
# the window opens with the first image (no obstacle_distance overlay, e.g. the MuJoCo twin of sim_mujoco.sh: no window)
RTD = ('Real time distance', '/obstacle_distance/overlay_image')
HOLD = {1: ('HELD', (0, 200, 0)), 2: ('empty hand', (0, 200, 255)), 3: ('object alone', (0, 140, 255)), 0: ('nothing', (160, 160, 160))}


def _box(x0, x1, y0, y1, z0, z1):
    v = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    q = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [v[list(f)] for f in q]


def hand_faces():
    """The Franka Hand's body (collision mesh, 200 triangles) and one finger (pads at y = 0), in fr3_hand / finger frames (m)."""
    body = []
    try:
        path = get_package_share_directory('franka_description') + '/meshes/robot_ee/franka_hand_white/collision/hand.stl'
        with open(path, 'rb') as f:
            f.seek(80)
            k = int(np.frombuffer(f.read(4), '<u4')[0])
            d = np.frombuffer(f.read(50 * k), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        body = [t.astype(float) for t in d['v']]
    except Exception as error:  # noqa: BLE001
        print(f'hand mesh: {error!r}, a box instead', flush=True)
        body = _box(-0.032, 0.032, -0.102, 0.102, -0.026, 0.066)
    finger = _box(-0.0105, 0.0105, 0.0, 0.0255, 0.0, 0.020) + _box(-0.0105, 0.0105, 0.0, 0.0115, 0.020, 0.0536)
    return body, finger


def draw_hand(n, im, K, R, t, Rh, ph, width, s, off=(0.0, 0.0)):
    """The simulated hand over the image: faces sorted far to near, lit from the camera. Rh, ph: fr3_hand -> base;
    off: the image's top-left corner in the scaled image (the zoomed inset)."""
    if n.hand_mesh is None:
        n.hand_mesh = hand_faces()
    body, finger = n.hand_mesh
    flip = np.array([-1.0, -1.0, 1.0])   # the right finger = the left one turned by 180 deg about the hand's z
    sh = np.array([0.0, 0.5 * width, 0.0584])
    parts = [(f, (235, 190, 120)) for f in body] + [(f + sh, (0, 140, 255)) for f in finger] + [((f + sh) * flip, (0, 140, 255)) for f in finger]
    out = []
    for f, col in parts:
        c = (f @ Rh.T + ph - t) @ R      # base -> camera
        if c[:, 2].min() <= 0.05:
            return
        nrm = np.cross(c[1] - c[0], c[2] - c[0])
        lit = abs(nrm[2]) / (np.linalg.norm(nrm) + 1e-12)
        uv = np.column_stack([K[0] * c[:, 0] / c[:, 2] + K[2], K[4] * c[:, 1] / c[:, 2] + K[5]]) * s - np.asarray(off, float)
        out.append((c[:, 2].mean(), np.round(uv).astype(np.int32), tuple(float(x * (0.45 + 0.55 * lit)) for x in col)))
    P = np.vstack([o[1] for o in out])
    x0, y0 = np.maximum(P.min(0) - 2, 0)
    x1, y1 = np.minimum(P.max(0) + 3, [im.shape[1], im.shape[0]])
    if x1 <= x0 or y1 <= y0:
        return
    roi = im[y0:y1, x0:x1]
    top = roi.copy()
    for _, uv, col in sorted(out, key=lambda o: -o[0]):
        cv2.fillConvexPoly(top, uv - np.array([x0, y0], np.int32), col, cv2.LINE_AA)
    roi[:] = cv2.addWeighted(top, 0.85, roi, 0.15, 0.0)


INSET_W, INSET_H, INSET_ZOOM = 300, 230, 3.2


def hand_inset(n, im0, K, R, t, Rh, ph, width):
    """The camera image around the hand, enlarged, the simulated hand drawn at that size (z: on / off)."""
    c = project(K, R, t, ph + Rh @ np.array([0.0, 0.0, 0.06]), 1.0)
    if c is None or not n.inset_on:
        return None
    w_, h_ = int(INSET_W / INSET_ZOOM), int(INSET_H / INSET_ZOOM)
    if im0.shape[1] < w_ or im0.shape[0] < h_:
        return None
    x = int(np.clip(c[0] - w_ // 2, 0, im0.shape[1] - w_))
    y = int(np.clip(c[1] - h_ // 2, 0, im0.shape[0] - h_))
    out = cv2.resize(im0[y:y + h_, x:x + w_], (int(w_ * INSET_ZOOM), int(h_ * INSET_ZOOM)), interpolation=cv2.INTER_LINEAR)
    draw_hand(n, out, K, R, t, Rh, ph, width, INSET_ZOOM, (x * INSET_ZOOM, y * INSET_ZOOM))
    cv2.putText(out, f'pinza {100 * width:.1f} cm', (8, out.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2, cv2.LINE_AA)
    cv2.rectangle(out, (0, 0), (out.shape[1] - 1, out.shape[0] - 1), (0, 220, 255), 2)
    return out


class Views(Node):
    def __init__(self):
        super().__init__('lab_views', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)] if os.environ.get('VIEWS_SIM') == '1' else [])
        self.raw, self.state = {}, dict(phase='?', obj=None, obj_t=0.0, d455=None, d455_t=0.0, hold=None, hold_t=0.0, armed=None,
                                        armed_t=0.0, gesture='')
        for name, topic, _ in TOPICS:
            self.create_subscription(Image, topic, lambda m, n=name: self.raw.__setitem__(n, m), 2, raw=True)
        self.create_subscription(Image, RTD[1], lambda m: self.raw.__setitem__(RTD[0], m), 2, raw=True)
        self.rtd = dict(t=0.0, d=None, link='')
        try:   # the per-link distances, for the status bar (the nearest control point of the moving part)
            from franka_thales_msgs.msg import MultiLinkDistance
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            self.create_subscription(MultiLinkDistance, '/cbf/per_link_distances', self.on_links,
                                     QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        except ImportError:
            pass
        self.create_subscription(String, '/handover/grasp_phase', self.on_phase, 10)
        self.create_subscription(Int8, '/handover/d405_hold', lambda m: self.state.update(hold=int(m.data), hold_t=time.time()), 10)
        self.create_subscription(Bool, '/handover/gripper_open_seen', lambda m: self.state.update(armed=bool(m.data), armed_t=time.time()), 10)
        self.create_subscription(String, '/handover/gesture', lambda m: self.state.update(gesture=m.data), 10)
        # 23/12 (the user: "the arrow in the inspect, the circle in the gesture"): the pointed spot with the fingertip, the gesture's reference
        self.create_subscription(String, '/handover/inspect_target', lambda m: self.state.update(inspect=parse_target(m.data), inspect_t=time.time()), 5)
        self.create_subscription(PointStamped, '/handover/gesture_reference',
                                 lambda m: self.state.update(ref=(m.point.x, m.point.y, m.point.z), ref_t=time.time()), 5)
        self.K = {}
        # the simulated hand (scripts/fake_franka_hand.py): its width, and its open / close service for the keys
        self.fake_w, self.fake_t, self.hand_mesh, self.inset_on = None, 0.0, None, True
        self.create_subscription(JointState, '/handover/fake_hand/joint_states', self.on_fake_hand, 2)
        self.hand_cli = self.create_client(SetBool, '/NS_1/gripper_controller/set_gripper')
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', lambda m: self.K.__setitem__('D455', m.k), 2)
        self.create_subscription(CameraInfo, '/d405/d405/color/camera_info', lambda m: self.K.__setitem__('D405', m.k), 2)
        self.create_subscription(PoseStamped, '/handover/tcp_target', lambda m: self.state.update(target=m, target_t=time.time()), 2)
        self.tf = None
        if D405_EXT is not None:
            self.tf = Buffer()
            TransformListener(self.tf, self)
        if HandState is not None:
            self.create_subscription(HandState, '/handover/hand_state', lambda m: self.state.update(hand=m, hand_t=time.time()), 5)
            self.create_subscription(GraspPose, '/handover/grasp_pose', lambda m: self.state.update(grasp=m, grasp_t=time.time()), 5)
        if HandObjectState is not None:
            self.create_subscription(HandObjectState, '/handover/hand_object', lambda m: self.state.update(obj=m, obj_t=time.time()), 10)
            self.create_subscription(HandObjectState, '/handover/d455_object',
                                     lambda m: self.state.update(d455=bool(m.valid and m.object_present), d455_t=time.time(), d455_msg=m), 10)


    def on_phase(self, m):
        p = m.data.split('|')[0]
        if p != self.state['phase']:
            self.state.update(phase=p, phase_t=time.time())

    def on_fake_hand(self, m):
        self.fake_w, self.fake_t = float(sum(m.position)), time.time()

    def move_fake_hand(self, close):
        if self.fake_w is None or time.time() - self.fake_t > 0.5 or not self.hand_cli.service_is_ready():
            print('no simulated hand: key ignored', flush=True)
            return
        self.hand_cli.call_async(SetBool.Request(data=close))
        print('simulated hand: ' + ('close' if close else 'open'), flush=True)

    def on_links(self, m):
        best = None
        for ld in m.links:
            d = float(getattr(ld, 'distance', np.inf))
            if np.isfinite(d) and (best is None or d < best[0]):
                best = (d, str(ld.robot_link_name))
        self.rtd = dict(t=time.time(), d=None if best is None else best[0], link='' if best is None else best[1])


def parse_target(text):
    """'target=x,y,z tip=x,y,z' (hand_tracker, base frame) -> (target, tip), or None."""
    try:
        d = dict(x.split('=') for x in text.split())
        return tuple(tuple(float(v) for v in d[k].split(',')) for k in ('target', 'tip'))
    except (ValueError, KeyError):
        return None


def draw_task(im, st, now, K, R, t, palm, s):
    """23/12: INSPECT: an arrow from the fingertip to the spot the robot chose (while the hand is still there, at most 6 s) and a ring on the spot,
    as long as it lasts; GESTURE: the ring of the reference point (green with the palm within 12 cm) and the palm's dot, as the tracker
    draws them while it waits for the hand, for the whole gesture."""
    f = cv2.FONT_HERSHEY_SIMPLEX
    x, tx = st.get('inspect'), st.get('inspect_t', 0.0)
    if st['phase'] == 'INSPECT' and x and tx >= st.get('phase_t', 0.0) - 0.3:
        g, tip = project(K, R, t, x[0], s), project(K, R, t, x[1], s)
        if g:
            cv2.circle(im, g, 16, (0, 170, 0), 3, cv2.LINE_AA)
            cv2.putText(im, 'inspect', (g[0] + 20, g[1] + 5), f, 0.55, (0, 170, 0), 2, cv2.LINE_AA)
            if tip and palm and now - tx < 6.0 and float(np.linalg.norm(np.subtract(palm, x[1]))) < 0.20:   # still pointing
                cv2.arrowedLine(im, tip, g, (0, 170, 0), 3, cv2.LINE_AA, tipLength=0.25)
    ref = st.get('ref')
    if st['phase'] == 'GESTURE' and ref and st.get('ref_t', 0.0) >= st.get('phase_t', 0.0) - 0.3:
        c, q = project(K, R, t, ref, s), project(K, R, t, palm, s) if palm else None
        near = palm is not None and float(np.linalg.norm(np.subtract(palm, ref))) <= 0.12
        if c and q and not near:
            cv2.line(im, q, c, (0, 220, 255), 1, cv2.LINE_AA)
        if c:
            cv2.circle(im, c, 17, (0, 200, 0) if near else (0, 220, 255), 3, cv2.LINE_AA)
            cv2.putText(im, 'gesture ref', (c[0] + 21, c[1] - 12), f, 0.5, (0, 220, 255), 2, cv2.LINE_AA)
        if q:
            cv2.circle(im, q, 6, (0, 255, 0), -1, cv2.LINE_AA)


def project(K, R, t, p, s):
    """Base point -> pixel of the shown image (scale s), or None behind the camera. R, t: camera -> base."""
    c = R.T @ (np.asarray(p, float) - t)
    if c[2] <= 0.05:
        return None
    return int(s * (K[0] * c[0] / c[2] + K[2])), int(s * (K[4] * c[1] / c[2] + K[5]))


def d405_pose(n):
    """D405 -> base now (TF base -> flange and d405_extrinsics), or None."""
    try:
        tf = n.tf.lookup_transform(D455_EXT[0], D405_EXT[0], Time()).transform
    except Exception:  # noqa: BLE001
        return None
    Rl = Rotation.from_quat([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]).as_matrix()
    return Rl @ D405_EXT[1], Rl @ D405_EXT[2] + np.array([tf.translation.x, tf.translation.y, tf.translation.z])


def polys(flat):
    """HandObjectState outline: pieces separated by (-1, -1)."""
    out, cur = [], []
    for u, v in zip(flat[0::2], flat[1::2]):
        if u < 0 and v < 0:
            if len(cur) > 2:
                out.append(np.array(cur, np.float32))
            cur = []
        else:
            cur.append((u, v))
    if len(cur) > 2:
        out.append(np.array(cur, np.float32))
    return out


def bar(im, items):
    """A status bar on top: (text, colour) items."""
    cv2.rectangle(im, (0, 0), (im.shape[1], 34), (30, 30, 30), -1)
    x = 8
    for text, col in items:
        cv2.putText(im, text, (x, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2, cv2.LINE_AA)
        x += cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.65, 2)[0][0] + 22


def main():
    # 26/11: OpenCV's own thread pool for resize / colour conversions: 3.4 cores busy with three views on the laptop; one thread does it
    cv2.setNumThreads(1)
    rclpy.init()
    n = Views()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    br = CvBridge()
    w, h = W // 2, H // 2 - 90  # a quarter of the screen each, less title bar and top panel
    shown, last = {}, {}
    # 20/11 (the user: "a video of the bag replay with the two cameras, what the robot would do, the voices, to annotate the problems"):
    # VIEWS_REC=<dir> also writes each shown view to <dir>/<view>/<k>.jpg (+ <view>.csv: k, wall time), for scripts/replay_video.py
    rec = os.environ.get('VIEWS_REC')
    writers = {}
    for name, _, y in TOPICS:
        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)  # the window is the image: sized by resizing the image
    while rclpy.ok():
        now, st = time.time(), n.state
        for name, _, y in TOPICS:
            if now - last.get(name, 0.0) < 1.0 / SHOW_HZ or name not in n.raw:
                continue
            raw = n.raw.pop(name)
            last[name] = now
            try:
                im = draw(n, br, raw, name, now, st, w, h)
            except Exception as error:  # noqa: BLE001  one view's error never stops the other
                print(f'{name}: {error!r}', flush=True)
                continue
            cv2.imshow(name, im)
            if rec:   # JPEG files (a killed process leaves no half-written video)
                key = 'd455' if '455' in name else 'd405'
                if key not in writers:
                    os.makedirs(os.path.join(rec, key), exist_ok=True)
                    writers[key] = [open(os.path.join(rec, key + '.csv'), 'w', buffering=1), 0]
                f, k_ = writers[key]
                # 21/11: at the video's height (480 px; the window's 870 px frames filled 3 GB in 18 min of a replay)
                small = cv2.resize(im, (int(im.shape[1] * 480 / im.shape[0]), 480), interpolation=cv2.INTER_AREA) if im.shape[0] > 480 else im
                cv2.imwrite(os.path.join(rec, key, f'{k_:06d}.jpg'), small, [cv2.IMWRITE_JPEG_QUALITY, 85])
                # 20/11: with VIEWS_SIM=1 (scripts/replay_slow.sh) the frame time is the bag's clock (/clock), else the wall
                f.write(f'{k_},{(n.get_clock().now().nanoseconds * 1e-9) if os.environ.get("VIEWS_SIM") == "1" else now:.4f}\n')
                writers[key][1] += 1
            k = shown.get(name, 0)
            if k in (0, 15, 60):  # a Qt window takes its position only once shown: place it at the first frames
                cv2.moveWindow(name, 0, y)
            shown[name] = k + 1
        if RTD[0] in n.raw and now - last.get(RTD[0], 0.0) >= 1.0 / 10.0:   # 26/11: the obstacle_distance view, 10 Hz as it publishes
            raw = n.raw.pop(RTD[0])
            last[RTD[0]] = now
            try:
                im = draw_rtd(n, br, raw, now, w, h)
                if RTD[0] not in shown:
                    cv2.namedWindow(RTD[0], cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
                cv2.imshow(RTD[0], im)
                k = shown.get(RTD[0], 0)
                if k in (0, 15, 60):
                    cv2.moveWindow(RTD[0], W // 2, H // 2)
                shown[RTD[0]] = k + 1
            except Exception as error:  # noqa: BLE001
                print(f'{RTD[0]}: {error!r}', flush=True)
        key = cv2.waitKey(10) & 0xFF
        if key == 27:
            break
        if key == ord('z'):
            n.inset_on = not n.inset_on
        if key in (ord('o'), ord('c')):
            n.move_fake_hand(key == ord('c'))
    for f, _ in writers.values():
        f.close()


TRAIL_S = float(os.environ.get('VIEWS_TRAIL_S', '2.0'))   # 26/11: 2 s (the user)


def draw_trail(im, pts, now, colour=(255, 90, 0), width=2, alpha=0.7):
    """26/11 (the user: "the gripper's path, thin, one line, 2 s, as Daniele's"): pts = [(t, (u, v))] of the gripper's pad in this image,
    the old ones already dropped; ONE continuous anti-aliased polyline, uniform colour at 0.7 opacity (dani-thesis human_visualizer.py:
    LINE_STRIP, one colour, the tail expiring). Magenta: Daniele's light grey vanishes on the light images."""
    # 26/11: only the rectangle around the trail (the whole image per frame took a core in lab_views)
    P = np.array([q for _, q in pts], np.int32)
    x0, y0 = np.maximum(P.min(0) - 12, 0)
    x1, y1 = np.minimum(P.max(0) + 13, [im.shape[1], im.shape[0]])
    if x1 <= x0 or y1 <= y0:
        return
    full, im = im, im[y0:y1, x0:x1]
    pts = [(t, (int(q[0] - x0), int(q[1] - y0))) for t, q in pts]
    mask = np.zeros(im.shape[:2], np.uint8)
    tail = np.zeros(im.shape[:2], np.uint8)
    for (ta, a), (_, b) in zip(pts[:-1], pts[1:]):
        age = (now - ta) / TRAIL_S
        if age < 0.6:      # the body of the line: whole, uniform
            cv2.line(mask, a, b, 255, width, cv2.LINE_AA)
        elif age < 1.0:    # the last 40 %: fading out and softly blurred (26/11, the user: "not gone so abruptly")
            cv2.line(tail, a, b, int(255 * (1.0 - age) / 0.4), width + 1, cv2.LINE_AA)
    mask = np.maximum(mask, cv2.GaussianBlur(tail, (7, 7), 1.6))
    al = (alpha * mask.astype(np.float32) / 255.0)[:, :, None]
    im[:] = (im * (1.0 - al) + np.array(colour, np.float32) * al).astype(np.uint8)

def draw_rtd(n, br, raw, now, w, h):
    """26/11: the obstacle_distance overlay, fitted to the quarter of the screen, with a bar: the nearest control point and its
    distance (green > 30 cm, orange 12-30 cm, red < 12 cm: the gesture's margin), or no distances."""
    im = br.imgmsg_to_cv2(deserialize_message(raw, Image), 'bgr8')
    s = min(w / im.shape[1], (h - 34) / im.shape[0])
    im = cv2.resize(im, (int(im.shape[1] * s), int(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
    im = cv2.copyMakeBorder(im, 34, 0, 0, 0, cv2.BORDER_CONSTANT, value=(30, 30, 30))
    r = n.rtd
    if r['d'] is None or now - r['t'] > 1.0:
        items = [('real time distance', (230, 230, 230)), ('nessuna distanza', (160, 160, 160))]
    else:
        col = (0, 200, 0) if r['d'] > 0.30 else (0, 165, 255) if r['d'] > 0.12 else (0, 0, 255)
        items = [('real time distance', (230, 230, 230)), (f'ostacolo piu vicino {100 * r["d"]:.1f} cm', col), (r['link'], (200, 200, 200))]
    bar(im, items)
    return im


def draw(n, br, raw, name, now, st, w, h):
    msg = deserialize_message(raw, Image)
    im = br.imgmsg_to_cv2(msg, 'bgr8')
    s = min(w / im.shape[1], h / im.shape[0])
    im0, inset = im, None
    im = cv2.resize(im, (int(im.shape[1] * s), int(im.shape[0] * s)), interpolation=cv2.INTER_AREA)
    d405 = name.startswith('D405')
    o = st['obj'] if now - st['obj_t'] < 0.5 else None
    present = o is not None and o.object_present
    if present and bool(o.gripper_camera) == d405:  # the outline on the camera whose detection it is
        for p in polys(list(o.contour_px)):
            cv2.polylines(im, [np.round(p * s).astype(np.int32)], True, (0, 255, 0), 2, cv2.LINE_AA)
    # 19/11 (the user: "I did not see the object's segmentation on the D455 for almost the whole run"): with the networks on both
    # cameras the hand pipeline mostly works on the D405; d455_object's own object (light blue) on the D455 view
    m4 = st.get('d455_msg') if now - st.get('d455_t', 0.0) < 0.5 else None
    if not d405 and m4 is not None and m4.object_present:
        for p in polys(list(m4.contour_px)):
            cv2.polylines(im, [np.round(p * s).astype(np.int32)], True, (255, 200, 0), 2, cv2.LINE_AA)
    hand = st.get('hand') if now - st.get('hand_t', 0.0) < 0.3 else None
    target = st.get('target') if now - st.get('target_t', 0.0) < 0.3 else None
    K = n.K.get('D405' if d405 else 'D455')
    pose = (d405_pose(n) if d405 else (D455_EXT[1], D455_EXT[2])) if (K is not None and D455_EXT is not None) else None
    if pose is not None:
        R, t = pose
        palm = (hand.palm_position.x, hand.palm_position.y, hand.palm_position.z) if hand is not None and hand.position_valid else None
        tg = (target.pose.position.x, target.pose.position.y, target.pose.position.z) if target is not None else None
        if tg is not None and n.fake_w is not None and not SHOW_FAKE_HAND:   # 23/12: no gripper: the flange's target, not the TCP's
            q_ = target.pose.orientation
            tg = tuple(np.asarray(tg) - Rotation.from_quat([q_.x, q_.y, q_.z, q_.w]).as_matrix() @ np.array([0.0, 0.0, TCP_Z]))
        pp = project(K, R, t, palm, s) if palm else None
        tp = project(K, R, t, tg, s) if tg else None
        if not d405 and pp and tp:
            cv2.line(im, pp, tp, (255, 255, 0), 1, cv2.LINE_AA)
        if pp and not d405:
            cv2.drawMarker(im, pp, (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
        # 27/11 (the user: "in gesture a trail on my hand too, as on the robot"): the palm's trail, green, as the tool's
        if palm and not d405:
            tr = getattr(n, 'trail3d_palm', [])
            pa = np.asarray(palm, float)
            if tr and np.linalg.norm(pa - tr[-1][1]) > 0.10:
                tr = []
            if not tr or np.linalg.norm(pa - tr[-1][1]) >= 0.002:
                tr.append((now, pa))
            n.trail3d_palm = [x for x in tr if now - x[0] <= TRAIL_S]
            pts = [(ta, uv) for ta, uv in ((ta, project(K, R, t, x, s)) for ta, x in n.trail3d_palm) if uv]
            if len(pts) >= 2:
                draw_trail(im, pts, now, colour=(0, 200, 0))
        if tp and not d405:
            cv2.circle(im, tp, 5, (0, 140, 255), 1, cv2.LINE_AA)   # 23/12 (the user): small, not over the robot
        # the real tool from TF base -> fr3_link8 (the joint states); the orange circle is the follow's target
        tool = None
        if not d405 and n.tf is not None:
            try:
                tf = n.tf.lookup_transform(D455_EXT[0], 'fr3_link8', Time())
                q_, t_ = tf.transform.rotation, tf.transform.translation
                Rt = Rotation.from_quat([q_.x, q_.y, q_.z, q_.w]).as_matrix() @ R_HAND
                pt = np.array([t_.x, t_.y, t_.z])
                bare = n.fake_w is not None and not SHOW_FAKE_HAND   # no real gripper on the arm
                tool = pt + Rt @ np.array([0.0, 0.0, 0.0 if bare else TCP_Z])   # 23/12 (the user): without the gripper the flange, and written so
                if n.fake_w is not None and not bare and now - n.fake_t < 0.5:
                    draw_hand(n, im, K, R, t, Rt, pt, n.fake_w, s)
                    inset = hand_inset(n, im0, K, R, t, Rt, pt, n.fake_w)
                    cv2.putText(im, f'pinza simulata {100 * n.fake_w:.1f} cm   [o] apri  [c] chiudi  [z] zoom', (8, im.shape[0] - 36),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2, cv2.LINE_AA)
                fl, fr, tc = (project(K, R, t, pt + Rt @ np.array(v), s)
                              for v in ((0.0, -FINGER_Y, FINGERS_Z), (0.0, FINGER_Y, FINGERS_Z), (0.0, 0.0, 0.0 if bare else TCP_Z)))
                # 26/11: the gripper's trail of the last second on the D455 view (3D points kept, projected on each frame)
                tr = getattr(n, 'trail3d', [])   # as Daniele's TraceBuffer: 2 mm spacing, cut on a 10 cm jump, older than TRAIL_S dropped
                if tr and np.linalg.norm(tool - tr[-1][1]) > 0.10:
                    tr = []
                if not tr or np.linalg.norm(tool - tr[-1][1]) >= 0.002:
                    tr.append((now, tool.copy()))
                else:
                    tr[-1] = (now, tr[-1][1])
                n.trail3d = [x for x in tr if now - x[0] <= TRAIL_S]
                pts = [(ta, project(K, R, t, pa, s)) for ta, pa in n.trail3d]
                pts = [(ta, uv) for ta, uv in pts if uv]
                if len(pts) >= 2:
                    draw_trail(im, pts, now)
                if fl and fr and not bare:
                    cv2.line(im, fl, fr, (0, 220, 255), 2, cv2.LINE_AA)
                if tc:
                    cv2.circle(im, tc, 3, (0, 220, 255), -1, cv2.LINE_AA)
                    fg = project(K, R, t, pt, s)   # 22/12: where the real robot ends; the tool is the hand's TCP, 10.3 cm further
                    if fg and n.fake_w is not None and not bare:
                        cv2.circle(im, fg, 4, (255, 0, 255), -1, cv2.LINE_AA)
                        cv2.putText(im, 'flangia', (fg[0] + 10, fg[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2, cv2.LINE_AA)
                    cv2.putText(im, 'flange' if bare else 'tool', (tc[0] + 8, tc[1] + 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 220, 255), 1, cv2.LINE_AA)
            except Exception:
                tool = None
        if not d405:
            draw_task(im, st, now, K, R, t, palm, s)
        if not d405 and palm and tg:
            v = hand.palm_velocity
            sp = float(np.linalg.norm([v.x, v.y, v.z])) if hand.velocity_valid else None
            ref = tool if tool is not None else tg   # 19/11: the distance from the real tool, not from the target
            txt = (f'hand {100 * np.linalg.norm(palm[:2]):.0f} cm from the base, {"flange" if n.fake_w is not None and not SHOW_FAKE_HAND else "tool"}-hand {100 * np.linalg.norm(np.subtract(ref, palm)):.0f} cm, '
                   + (f'v {sp:.2f} m/s' if sp is not None and np.isfinite(sp) else 'v -'))
            cv2.putText(im, txt, (8, im.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2, cv2.LINE_AA)
        g = st.get('grasp') if now - st.get('grasp_t', 0.0) < 0.5 else None
        if d405 and g is not None:  # the chosen grasp: pad point and the fingers (tool y: the closing direction) +-3 cm
            c = np.array([g.pose.position.x, g.pose.position.y, g.pose.position.z])
            Rg = Rotation.from_quat([g.pose.orientation.x, g.pose.orientation.y, g.pose.orientation.z, g.pose.orientation.w]).as_matrix()
            a, b, cp = (project(K, R, t, c + k * 0.03 * Rg[:, 1], s) for k in (-1, 1, 0))
            if a and b:
                cv2.line(im, a, b, (255, 200, 0), 3, cv2.LINE_AA)
            if cp:
                cv2.circle(im, cp, 7, (255, 200, 0), 2)
    if d405:
        hold = HOLD.get(st['hold'], HOLD[0]) if now - st['hold_t'] < 0.5 else ('nessuna mano', (160, 160, 160))
        armed = st['armed'] if now - st['armed_t'] < 0.5 else None
        bar(im, [('D405: ' + hold[0], hold[1]),
                 ('gripper ' + ('open' if armed else 'closed' if armed is False else '?'),
                  (0, 200, 0) if armed else (0, 0, 255) if armed is False else (160, 160, 160))])
    else:
        d455 = st['d455'] if now - st['d455_t'] < 0.5 else None
        g = st['gesture'].replace('active=', 'gesture ').replace('standby=', '/ ').replace('none', '-').split(' shoulders=')[0]
        bar(im, [(st['phase'], (255, 255, 255)),
                 ('hand+object: ' + ('YES' if present else 'no'), (0, 200, 0) if present else (160, 160, 160)),
                 ('D455 object: ' + ('YES' if d455 else 'no' if d455 is False else '-'), (0, 200, 0) if d455 else (160, 160, 160)),
                 (g, (200, 200, 0))])
        if inset is not None and im.shape[0] > inset.shape[0] + 40 and im.shape[1] > inset.shape[1]:
            im[38:38 + inset.shape[0], im.shape[1] - inset.shape[1] - 4:im.shape[1] - 4] = inset
    return im


if __name__ == '__main__':
    main()
