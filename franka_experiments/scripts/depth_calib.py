#!/usr/bin/env python3
"""D455 extrinsic from the DEPTH: the robot model aligned to the measured depth over many still poses (3/12/2026).

From kuka-thales (3/12/2026), for the FR3: franka_description's meshes of fr3_complete.yaml (the hand placed on
fr3_hand, -45 deg about z from fr3_link8, as in the URDF), the joints fr3_joint1..7 of /NS_1/franka/joint_states.

Why (KUKA lab): the AprilTag hand-eye measures the tag's lateral position well but its DISTANCE poorly at 1.6-1.8 m (solvePnP
on ~25 px). On 3/12 two tag runs ten minutes apart gave cameras 14 cm apart (10.5 cm along the optical axis), the
one accepted with a 3 mm test error; in the run its robot model sat ~5 cm behind the real arm (calibration residual
-9 cm against -3.7 on 26-27/11) and 40 % of the arm pixels came through the depth gate as obstacles. What the
distance pipeline needs is the robot model ON the measured depth: this fits exactly that, 6 DOF, point-to-plane
ICP between the depth pixels and the robot's visual meshes (FK of the recorded joints), robust and trimmed, all
poses together. Idea from Federico's scripts/calib/fit_extrinsics.py (branch tesi_federico_urbini), rewritten
for our topics, our meshes, the residual our log prints and a held-out check.

  capture   live: saves the median depth (+ colour, K, joints) at every new still pose of the robot
  bag       the same from a recorded bag (aligned depth + /joint_states)
  fit       fits, reports (held-out poses, the runtime 'calibration residual', the table plane), draws the check
            image, and with --apply writes config/camera_extrinsics.yaml

Container (ROS sourced):
  python3 depth_calib.py capture [--out DIR] [--max-poses 40]
  python3 depth_calib.py bag <bag_dir> [--out DIR]
  python3 depth_calib.py fit <DIR> [--init camera_extrinsics.yaml] [--apply]
"""
from __future__ import annotations

import argparse
import datetime
import glob
import os
import sys
import time
from collections import deque

import numpy as np
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

PKG_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, PKG_SRC)
EXT = os.path.join(PKG_SRC, 'config', 'camera_extrinsics.yaml')
OUT_ROOT = '/ros2_ws/experiment_logs/depth_calib'
JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
DEPTH_TOPIC = '/camera/camera/aligned_depth_to_color/image_raw'
INFO_TOPIC = '/camera/camera/aligned_depth_to_color/camera_info'
COLOR_TOPIC = '/camera/camera/color/image_raw'
JS_TOPIC = '/NS_1/franka/joint_states'
# The frame a mesh of fr3_complete.yaml really sits on (the hand: fr3_hand, rotated from fr3_link8)
MESH_FRAMES = {'fr3_link8': 'fr3_hand'}
TOOL_FRAME = 'fr3_hand_tcp'   # --exclude-tool is measured from here

STILL_WINDOW_S = 0.5        # the joints within STILL_TOL over this window = still
STILL_TOL = 0.002           # rad (0.11 deg)
NEW_POSE = 0.03             # rad on some joint from every pose already saved
FRAMES_PER_POSE = 9         # depth frames medianed per pose


# ── acquisition (live and bag share it) ───────────────────────────────────────────────────────

class StillPoseSampler:
    """Feeds joints and depth frames; emits (q, median depth) once per new still pose."""

    def __init__(self):
        self.js = deque()
        self.saved_q = []
        self.frames = []
        self.frames_q = None

    def joints(self, t, q):
        self.js.append((t, q))
        while self.js and t - self.js[0][0] > 2.0:
            self.js.popleft()

    def _still_q(self, t):
        win = [q for (tq, q) in self.js if t - STILL_WINDOW_S <= tq <= t + 0.05]
        if len(win) < 5 or self.js[0][0] > t - STILL_WINDOW_S:
            return None
        win = np.array(win)
        return win.mean(0) if np.ptp(win, 0).max() < STILL_TOL else None

    def depth(self, t, depth):
        q = self._still_q(t)
        if q is None or any(np.abs(q - s).max() < NEW_POSE for s in self.saved_q):
            self.frames, self.frames_q = [], None
            return None
        if self.frames_q is not None and np.abs(q - self.frames_q).max() > STILL_TOL:
            self.frames = []
        self.frames_q = q
        self.frames.append(depth)
        if len(self.frames) < FRAMES_PER_POSE:
            return None
        stack = np.stack(self.frames).astype(np.float32)
        stack[stack == 0] = np.nan
        with np.errstate(all='ignore'), __import__('warnings').catch_warnings():
            __import__('warnings').simplefilter('ignore')
            med = np.nanmedian(stack, 0)
            valid = np.sum(np.isfinite(stack), 0) >= FRAMES_PER_POSE // 2 + 1
        med = np.where(valid & np.isfinite(med), med, 0).astype(np.uint16)
        self.saved_q.append(q)
        self.frames, self.frames_q = [], None
        return q, med


def save_pose(out, k, q, depth, K, color, stamp):
    np.savez_compressed(os.path.join(out, f'pose_{k:03d}.npz'), depth=depth, K=K, q=q, t=stamp)
    if color is not None:
        import cv2
        cv2.imwrite(os.path.join(out, f'pose_{k:03d}.jpg'), color)


def image_to_np(msg):
    if msg.encoding in ('16UC1', 'mono16'):
        a = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        return a.copy()
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    return a[:, :, ::-1].copy() if msg.encoding == 'rgb8' else a.copy()


def js_to_q(msg):
    pos = dict(zip(msg.name, msg.position))
    return np.array([pos[j] for j in JOINTS]) if all(j in pos for j in JOINTS) else None


def cmd_capture(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, JointState

    out = args.out or os.path.join(OUT_ROOT, datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    node = Node('depth_calib_capture')
    st = dict(K=None, color=None, n=0, sampler=StillPoseSampler(), last_log=0.0, depth_n=0)

    def on_js(m):
        q = js_to_q(m)
        if q is not None:
            st['sampler'].joints(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, q)

    def on_info(m):
        st['K'] = np.array(m.k, float)

    def on_color(m):
        st['color'] = m

    def on_depth(m):
        st['depth_n'] += 1
        if st['K'] is None:
            return
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        r = st['sampler'].depth(t, image_to_np(m))
        if r is None:
            return
        q, med = r
        col = image_to_np(st['color']) if st['color'] is not None else None
        save_pose(out, st['n'], q, med, st['K'], col, t)
        st['n'] += 1
        node.get_logger().info(f'pose {st["n"]}: q {np.degrees(q).round(1).tolist()} deg, '
                               f'{np.count_nonzero(med) / med.size:.0%} depth valid -> {out}')

    node.create_subscription(JointState, JS_TOPIC, on_js, 50)
    node.create_subscription(CameraInfo, INFO_TOPIC, on_info, qos_profile_sensor_data)
    node.create_subscription(Image, COLOR_TOPIC, on_color, qos_profile_sensor_data)
    node.create_subscription(Image, DEPTH_TOPIC, on_depth, qos_profile_sensor_data)
    node.get_logger().info(f'waiting for still poses (joints still {STILL_WINDOW_S} s, {NEW_POSE} rad apart); '
                           f'Ctrl-C to stop. Output {out}')
    try:
        while rclpy.ok() and st['n'] < args.max_poses:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now - st['last_log'] > 10.0:
                st['last_log'] = now
                node.get_logger().info(f'{st["n"]} poses saved; depth frames received {st["depth_n"]}, '
                                       f'camera_info {"ok" if st["K"] is not None else "MISSING"}, '
                                       f'joint states {len(st["sampler"].js)} in the last 2 s')
    except KeyboardInterrupt:
        pass
    print(f'{st["n"]} poses in {out}')
    node.destroy_node()
    rclpy.try_shutdown()


def cmd_bag(args):
    global STILL_TOL, FRAMES_PER_POSE
    STILL_TOL, FRAMES_PER_POSE = args.still_tol, args.frames
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image, JointState

    out = args.out or os.path.join(OUT_ROOT, 'bag_' + os.path.basename(os.path.normpath(args.bag)))
    os.makedirs(out, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    # the 1 kHz joint states if the bag has them, else the 30 Hz republisher (older FR3 bags)
    recorded = {t.name for t in reader.get_all_topics_and_types()}
    js_topic = next((t for t in (JS_TOPIC, '/NS_1/joint_states') if t in recorded), JS_TOPIC)
    print(f'joints from {js_topic}', flush=True)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[DEPTH_TOPIC, INFO_TOPIC, js_topic, COLOR_TOPIC]))
    types = {DEPTH_TOPIC: Image, INFO_TOPIC: CameraInfo, js_topic: JointState, COLOR_TOPIC: Image}
    sampler, K, color, n, t0 = StillPoseSampler(), None, None, 0, None
    while reader.has_next() and n < args.max_poses:
        topic, data, tb = reader.read_next()
        t0 = t0 or tb
        if args.max_s and (tb - t0) * 1e-9 > args.max_s:
            break
        if topic == COLOR_TOPIC:
            color = data            # deserialized only when a pose is saved
            continue
        m = deserialize_message(data, types[topic])
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if topic == js_topic:
            q = js_to_q(m)
            if q is not None:
                sampler.joints(t, q)
        elif topic == INFO_TOPIC:
            K = np.array(m.k, float)
        elif K is not None:
            r = sampler.depth(t, image_to_np(m))
            if r is not None:
                col = image_to_np(deserialize_message(color, Image)) if color is not None else None
                save_pose(out, n, r[0], r[1], K, col, t)
                n += 1
                print(f'pose {n} at {(tb - t0) * 1e-9:.0f} s', flush=True)
    print(f'{n} poses in {out}')


# ── model ─────────────────────────────────────────────────────────────────────────────────────

class RobotModel:
    """Visual-mesh samples (with normals) per link and FK, in the base frame."""

    def __init__(self, n_per_link=6000, seed=0):
        import trimesh
        from ament_index_python.packages import get_package_share_directory
        from franka_experiments.utils import kinematics
        from franka_experiments.utils.config import load_package_config
        import pinocchio as pin
        self.pin = pin
        cfg = load_package_config('complete')['meshes']
        root = get_package_share_directory(cfg.get('package', 'franka_description'))
        self.links, self.runtime_links = {}, {}
        rng_state = np.random.get_state()
        np.random.seed(seed)
        for link, rel in cfg['files'].items():
            vis = os.path.join(root, rel.replace('/collision/', '/visual/'))
            mesh = trimesh.load(vis if os.path.exists(vis) else os.path.join(root, rel), force='mesh')
            p, fi = trimesh.sample.sample_surface(mesh, n_per_link)
            self.links[link] = (np.asarray(p), np.asarray(mesh.face_normals[fi]))
            # what real_time_distance projects (its calibration residual, reproduced here)
            col = trimesh.load(os.path.join(root, rel), force='mesh')
            self.runtime_links[link] = np.asarray(col.sample(int(cfg.get('sample_points_per_link', 300))))
        np.random.set_state(rng_state)
        self.model, self.data = kinematics.load_pinocchio_model(kinematics.generate_urdf_from_xacro())
        self.qidx = [self.model.joints[self.model.getJointId(j)].idx_q for j in JOINTS]

    def transforms(self, q):
        x = np.zeros(self.model.nq)
        x[self.qidx] = q
        self.pin.forwardKinematics(self.model, self.data, x)
        self.pin.updateFramePlacements(self.model, self.data)
        T = {}
        for name in list(self.links) + [TOOL_FRAME]:
            frame = MESH_FRAMES.get(name, name)
            if not self.model.existFrame(frame):
                frame = name
            M = self.data.oMf[self.model.getFrameId(frame)]
            T[name] = (np.array(M.rotation), np.array(M.translation))
        return T

    def cloud(self, q, exclude_near_tool):
        T = self.transforms(q)
        P, N = [], []
        tool = T[TOOL_FRAME][1]
        for link, (p, n) in self.links.items():
            R, t = T[link]
            pb, nb = p @ R.T + t, n @ R.T
            keep = np.linalg.norm(pb - tool, axis=1) > exclude_near_tool
            P.append(pb[keep])
            N.append(nb[keep])
        return np.vstack(P), np.vstack(N), tool

    def runtime_samples(self, q):
        T = self.transforms(q)
        return {link: p @ T[link][0].T + T[link][1] for link, p in self.runtime_links.items()}


# ── fit ───────────────────────────────────────────────────────────────────────────────────────

def load_ext(path):
    e = yaml.safe_load(open(path))
    return (Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(),
            np.array([e['translation'][k] for k in 'xyz']))


def backproject(depth, K, stride):
    d = depth[::stride, ::stride].astype(np.float64) * 1e-3
    v, u = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = (d > 0.3) & (d < 3.5)
    z = d[ok]
    return np.c_[(u[ok] - K[2]) * z / K[0], (v[ok] - K[5]) * z / K[4], z]


class Pose:
    def __init__(self, f, model, R0, t0, args):
        z = np.load(f)
        self.name = os.path.basename(f)[:-4]
        self.depth, self.K, self.q = z['depth'], z['K'], z['q']
        stride = max(1, int(round(self.depth.shape[1] / 320)))
        pc = backproject(self.depth, self.K, stride)
        self.M, self.Nm, tool = model.cloud(self.q, args.exclude_tool)
        self.tree = cKDTree(self.M)
        # the camera points near the model under the start guess, far from the tool (tag / gripper not modelled)
        pb = pc @ R0.T + t0
        d, _ = self.tree.query(pb, distance_upper_bound=args.gate0)
        keep = np.isfinite(d) & (np.linalg.norm(pb - tool, axis=1) > args.exclude_tool)
        self.pc = pc[keep]
        self.pc_all = pc
        # the top of the cart under the base (the robot is bolted on it: a plane z = h of the base frame), away from
        # the robot: it pins the two tilts that the arm alone leaves soft with few poses
        r = np.hypot(pb[:, 0], pb[:, 1])
        dm, _ = self.tree.query(pb, distance_upper_bound=0.04)
        top = (r > 0.18) & (r < 0.6) & (pb[:, 2] > -0.15) & (pb[:, 2] < 0.08) & ~np.isfinite(dm)
        self.plane_pc = pc[top]
        self.runtime = model.runtime_samples(self.q)

    def match(self, R, t, thr):
        pb = self.pc @ R.T + t
        d, i = self.tree.query(pb, distance_upper_bound=thr)
        ok = np.isfinite(d)
        return pb[ok], self.M[i[ok]], self.Nm[i[ok]], d[ok]

    def score(self, R, t, thr=0.05):
        _, _, _, d = self.match(R, t, thr)
        return np.median(d) if len(d) > 100 else np.nan


def plane_height(poses, R, t):
    z = np.concatenate([(p.plane_pc @ R.T + t)[:, 2] for p in poses]) if poses else np.empty(0)
    if len(z) < 300:
        return None, z
    h, e = np.histogram(z, bins=np.arange(-0.15, 0.08, 0.005))
    return e[np.argmax(h)] + 0.0025, z


def icp(poses, R, t, iters=60, thr0=0.10, thr_min=0.015, huber=0.01, plane_w=2.0):
    """Point-to-plane on the robot meshes (each pose weighted 1) + the cart top as a horizontal plane (plane_w)."""
    h, _ = plane_height(poses, R, t)
    for it in range(iters):
        thr = max(thr_min, thr0 * 0.92 ** it)
        H, g = np.zeros((6, 6)), np.zeros(6)
        if h is not None and plane_w > 0:
            pb = np.vstack([p.plane_pc @ R.T + t for p in poses])
            pb = pb[np.abs(pb[:, 2] - h) < max(thr, 0.02)]
            if len(pb) > 300:
                h = float(np.median(pb[:, 2]))
                n = np.tile([0.0, 0.0, 1.0], (len(pb), 1))
                r = pb[:, 2] - h
                J = np.c_[np.cross(pb, n), n]
                w = np.where(np.abs(r) < huber, 1.0, huber / np.abs(r)) * plane_w / len(pb)
                H += J.T @ (J * w[:, None])
                g += J.T @ (w * r)
        for p in poses:
            pb, m, n, d = p.match(R, t, thr)
            if len(pb) < 100:
                continue
            r = np.einsum('ij,ij->i', pb - m, n)
            J = np.c_[np.cross(pb, n), n]
            w = np.where(np.abs(r) < huber, 1.0, huber / np.abs(r)) / len(pb)   # each pose counts the same
            H += J.T @ (J * w[:, None])
            g += J.T @ (w * r)
        dx = -np.linalg.solve(H + 1e-9 * np.eye(6), g)
        dR = Rotation.from_rotvec(dx[:3]).as_matrix()
        R, t = dR @ R, dR @ t + dx[3:]
        if np.linalg.norm(dx[:3]) < 1e-6 and np.linalg.norm(dx[3:]) < 1e-6 and thr == thr_min:
            break
    return R, t, h


def runtime_residual(p, R, t):
    from franka_experiments.utils.calibration_check import calibration_residual
    return calibration_residual(p.runtime, R, t, p.K.reshape(3, 3), p.depth.astype(np.float64) * 1e-3,
                                min_depth=0.15, max_depth=4.0, gate_m=0.12)


def table_plane(poses, R, t):
    """The cart top under the base, fitted freely (SVD on the points within 1.5 cm of its height): (tilt deg, z m,
    n points, rms mm). Bolted on it, the base's xy plane is parallel to it: the tilt should be ~0."""
    h, _ = plane_height(poses, R, t)
    if h is None:
        return None
    P = np.vstack([p.plane_pc @ R.T + t for p in poses])
    P = P[np.abs(P[:, 2] - h) < 0.015]
    if len(P) < 300:
        return None
    c = P.mean(0)
    n = np.linalg.svd(P - c, full_matrices=False)[2][2]
    n = n if n[2] > 0 else -n
    rms = np.sqrt(np.mean(((P - c) @ n) ** 2))
    return np.degrees(np.arccos(min(1.0, n[2]))), float(c[2]), len(P), 1000 * rms


def draw(poses, sols, out_jpg):
    import cv2
    tiles = []
    for p in poses[:: max(1, len(poses) // 8)][:8]:
        jpg = p.path[:-4] + '.jpg'
        if not os.path.exists(jpg):
            continue
        im = cv2.imread(jpg)
        if im.shape[:2] != p.depth.shape:
            im = cv2.resize(im, (p.depth.shape[1], p.depth.shape[0]))
        K = p.K
        for (R, t, col) in sols:
            c = (p.M[::8] - t) @ R
            c = c[c[:, 2] > 0.1]
            u = (K[0] * c[:, 0] / c[:, 2] + K[2]).astype(int)
            v = (K[4] * c[:, 1] / c[:, 2] + K[5]).astype(int)
            ok = (u >= 0) & (v >= 0) & (u < im.shape[1]) & (v < im.shape[0])
            im[v[ok], u[ok]] = col
        cv2.putText(im, f'{p.name}: red = in use, green = fitted', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (255, 255, 255), 2)
        tiles.append(cv2.resize(im, (640, int(640 * im.shape[0] / im.shape[1]))))
    if not tiles:
        return None
    while len(tiles) % 2:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(out_jpg, np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)]))
    return out_jpg


def describe(R, t, R0, t0):
    dR = np.degrees(Rotation.from_matrix(R @ R0.T).magnitude())
    ax = R0[:, 2]
    dt = t - t0
    return f'{100 * np.linalg.norm(dt):.1f} cm ({100 * dt @ ax:+.1f} along the optical axis) / {dR:.2f} deg'


def cmd_fit(args):
    files = sorted(glob.glob(os.path.join(args.dir, 'pose_*.npz')))
    if len(files) < 4:
        sys.exit(f'{len(files)} poses in {args.dir}: at least 4 needed (10+ better)')
    R0, t0 = load_ext(args.init)
    model = RobotModel()
    poses = []
    for f in files:
        p = Pose(f, model, R0, t0, args)
        p.path = f
        if len(p.pc) > 300:
            poses.append(p)
    Q = np.array([p.q for p in poses])
    print(f'{len(poses)} poses ({len(files)} files); joint spread [deg] {np.degrees(np.ptp(Q, 0)).round(0).tolist()}; '
          f'start: {os.path.basename(args.init)}')

    # held out: fit on half the poses, scored on the other half (both ways)
    A, B = poses[::2], poses[1::2]
    halves, held = [], []
    for name, fit_on, test_on in (('even->odd', A, B), ('odd->even', B, A)):
        R, t, _ = icp(fit_on, R0.copy(), t0.copy(), plane_w=args.plane_w)
        s0 = np.nanmedian([p.score(R0, t0) for p in test_on])
        s1 = np.nanmedian([p.score(R, t) for p in test_on])
        halves.append((R, t))
        held.append((s0, s1))
        print(f'  held out {name}: median depth-to-model distance {1000 * s0:.1f} -> {1000 * s1:.1f} mm; '
              f'change {describe(R, t, R0, t0)}')
    # the two halves must agree where it matters: on the robot's own points (the camera position and angle can
    # trade against each other at 1.7 m without moving anything the pipeline uses)
    pts = np.vstack([p.M[::50] for p in poses])
    (Ra, ta), (Rb, tb) = halves
    ca, cb = (pts - ta) @ Ra, (pts - tb) @ Rb
    halves_mm = 1000 * np.median(np.linalg.norm(ca - cb, axis=1))
    R, t, h = icp(poses, R0.copy(), t0.copy(), plane_w=args.plane_w)
    print(f'cart top under the base: {len(plane_height(poses, R, t)[1])} points, z {100 * h:+.1f} cm in the base frame'
          if h is not None else 'cart top under the base: not seen (fit on the robot alone)')
    per = np.array([[p.score(R0, t0), p.score(R, t)] for p in poses])
    print(f'all poses: median depth-to-model distance {1000 * np.nanmedian(per[:, 0]):.1f} -> '
          f'{1000 * np.nanmedian(per[:, 1]):.1f} mm (worst pose {1000 * np.nanmax(per[:, 1]):.1f} mm)')
    print(f'change: {describe(R, t, R0, t0)}')
    c0, c1 = (pts - t0) @ R0, (pts - t) @ R
    moved_mm = 1000 * np.median(np.linalg.norm(c1 - c0, axis=1))
    print(f'the robot seen from the camera: moves {moved_mm:.1f} mm (median) from the start calibration; the two '
          f'half fits differ by {halves_mm:.1f} mm on it')
    problems = []
    if len(poses) < 10:
        problems.append(f'only {len(poses)} poses (10+)')
    if np.nanmedian(per[:, 1]) > 0.012:
        problems.append(f'the model is {1000 * np.nanmedian(per[:, 1]):.1f} mm from the depth after the fit (> 12)')
    if halves_mm > 8.0:
        problems.append(f'the two halves disagree by {halves_mm:.1f} mm (> 8): more, more varied poses')
    if any(s1 > s0 + 0.0005 for s0, s1 in held):
        problems.append('a held-out half got worse')
    if moved_mm > 150 or np.degrees(Rotation.from_matrix(R @ R0.T).magnitude()) > 10:
        problems.append('a change over 15 cm / 10 deg: wrong start calibration or wrong joints')
    for tag, (Rx, tx) in (('in use', (R0, t0)), ('fitted', (R, t))):
        rr = [runtime_residual(p, Rx, tx) for p in poses]
        med = np.nanmedian([r.median_m for r in rr])
        leak = np.nanmedian([r.leak_frac for r in rr])
        tp = table_plane(poses, Rx, tx)
        tps = (f'cart top tilt {tp[0]:.2f} deg at z {100 * tp[1]:+.1f} cm ({tp[2]} pts, rms {tp[3]:.1f} mm)'
               if tp else 'cart top not found')
        print(f'  {tag}: runtime calibration residual {100 * med:+.1f} cm, {100 * leak:.0f} % of the arm past the '
              f'12 cm gate; {tps}')
    jpg = draw(poses, [(R0, t0, (0, 0, 255)), (R, t, (0, 255, 0))], os.path.join(args.dir, 'check.jpg'))
    if jpg:
        print(f'check image: {jpg}')
    q = Rotation.from_matrix(R).as_quat()
    res = dict(t=t.tolist(), q=q.tolist())
    yaml.safe_dump(res, open(os.path.join(args.dir, 'fit.yaml'), 'w'))
    print('VERDICT: ' + ('OK' if not problems else 'NOT reliable: ' + '; '.join(problems)))
    if args.apply and problems and not args.force:
        sys.exit('NOT written (--force to write anyway)')
    if args.apply:
        with open(EXT, 'w') as f:
            f.write(f'# D455 from the depth, {datetime.date.today()} (scripts/depth_calib.py fit, '
                    f'{len(poses)} poses of {os.path.basename(os.path.normpath(args.dir))}): robot model on the depth '
                    f'{1000 * np.nanmedian(per[:, 1]):.1f} mm; change from {os.path.basename(args.init)} '
                    f'{describe(R, t, R0, t0)}\n')
            yaml.safe_dump({'parent_frame': 'base', 'child_frame': 'camera_color_optical_frame',
                            'translation': dict(zip('xyz', map(lambda v: round(float(v), 6), t))),
                            'rotation': dict(zip('xyzw', map(lambda v: round(float(v), 6), q)))},
                           f, sort_keys=False)
        print(f'written {EXT}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('capture')
    c.add_argument('--out')
    c.add_argument('--max-poses', type=int, default=60)
    b = sub.add_parser('bag')
    b.add_argument('bag')
    b.add_argument('--out')
    b.add_argument('--max-poses', type=int, default=40)
    b.add_argument('--max-s', type=float, default=0.0)
    b.add_argument('--still-tol', type=float, default=STILL_TOL, help='rad over the window (looser for runs)')
    b.add_argument('--frames', type=int, default=FRAMES_PER_POSE)
    f = sub.add_parser('fit')
    f.add_argument('dir')
    f.add_argument('--init', default=EXT)
    f.add_argument('--apply', action='store_true')
    f.add_argument('--force', action='store_true', help='--apply even when the checks fail')
    f.add_argument('--exclude-tool', type=float, default=0.0,
                   help='m around fr3_hand_tcp left out (an AprilTag plate or an object in the hand: the hand is modelled)')
    f.add_argument('--plane-w', type=float, default=2.0, help='weight of the cart top (in poses); 0 = off')
    f.add_argument('--gate0', type=float, default=0.20, help='m from the model under the start guess')
    a = ap.parse_args()
    {'capture': cmd_capture, 'bag': cmd_bag, 'fit': cmd_fit}[a.cmd](a)


if __name__ == '__main__':
    main()
