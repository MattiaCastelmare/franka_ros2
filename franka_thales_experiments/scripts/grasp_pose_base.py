#!/usr/bin/env python3
"""FR3 grasp pose node, base: inputs, D405 frames and the publishing (grasp_pose_rl.py is the node that runs: rules + evaluator).

Flow: the D405 RGB-D frame + its object outline (HandObjectState, object_in_hand) + the hand (tracker, D405 skeleton) -> frame() picks
the newest D405 frame with the detection -> step() builds the object's points, asks the subclass's backend for grasps, checks them
(object between the fingers, clear of the hand skeleton and surface, collisions with the D405 points, approach cone, palm side) ->
publish() sends the chosen grasp (/handover/grasp_pose, base frame, Franka TCP convention: z approach, y closing), republished between
two cycles moved with the object (optical flow of the outline, propagate_s). The tracker first: a cycle waits tracker_yield_s after the
hand tracker skipped a camera frame. Twin lockstep: the cycle runs in the node's tick with ls_latency_s of simulated compute time.
"""

import os
import site
import sys
import threading
import time

from collections import deque

import cv2
import mediapipe as mp
import numpy as np
import pinocchio as pin
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from franka_thales_msgs.msg import (GraspPose, HandObjectState, HandoverDistance, HandoverObserver, HandState,
                             HandTrackingFiltered, HandTrackingRaw)
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from franka_experiments.utils.kinematics import compute_arm_jacobian, so3_log

TRACKED = (HandTrackingFiltered.TRACKING, HandTrackingFiltered.PREDICT_ONLY)
# hand skeleton: bones between the 21 keypoints (MediaPipe order), finger radius, free gap to the gripper
BONES = np.array([(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (0, 9), (9, 10), (10, 11),
                  (11, 12), (0, 13), (13, 14), (14, 15), (15, 16), (0, 17), (17, 18), (18, 19), (19, 20), (5, 9),
                  (9, 13), (13, 17)])
BONE_R, HAND_GAP = 0.01, float(os.environ.get('GRASP_HAND_GAP_M', '0.025'))   # 10/12 17:00: 0.015 -> 0.025 (twin: 16-17 % of the closings within 5 mm of the hand, bench 3 %)
BODY_GAP = float(os.environ.get('GRASP_BODY_GAP_M', '0.01'))   # 10/12: the Franka Hand's body this far from the skin of the bones (skeleton_clear)
# object between the fingers: points in the finger slab (FINGER_L x opening x 2 SLAB_Z), at least MIN_IN within
# the opening, at most MAX_OUT of them beyond the pads, centre within CENTRE of the half opening
FINGER_L, SLAB_Z, MIN_IN, MAX_OUT, CENTRE = 0.06, 0.01, 15, 0.10, 0.35


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def outline_centre(mask, depth, R, t_cam, K, shift=(0.0, 0.0), scale=1.0):
    """Base-frame centre of the outline mask moved by shift (px) in a D405 frame: mean pixel, median depth (depth
    image x scale = m)."""
    fx, fy, cx, cy = K
    v, u = np.nonzero(mask)
    u, v = np.round(u + shift[0]).astype(int), np.round(v + shift[1]).astype(int)
    ok = (u >= 0) & (u < depth.shape[1]) & (v >= 0) & (v < depth.shape[0])
    z = depth[v[ok], u[ok]].astype(np.float32) * scale
    z = z[(z > 0.07) & (z < 1.0)]
    if len(z) < 30:
        return None
    z = float(np.median(z))
    return R @ np.array([(u[ok].mean() - cx) * z / fx, (v[ok].mean() - cy) * z / fy, z]) + t_cam


def flow_shift(grey0, grey1, corners):
    """Median Lucas-Kanade shift (px) of corners from grey0 to grey1, forward-backward checked; None if < 5 agree."""
    p1, ok, _ = cv2.calcOpticalFlowPyrLK(grey0, grey1, corners, None, winSize=(21, 21), maxLevel=3)
    back, ok2, _ = cv2.calcOpticalFlowPyrLK(grey1, grey0, p1, None, winSize=(21, 21), maxLevel=3)
    good = (ok.ravel() == 1) & (ok2.ravel() == 1) & (np.linalg.norm(back - corners, axis=2).ravel() < 1.0)
    return np.median((p1 - corners)[good].reshape(-1, 2), axis=0) if good.sum() >= 5 else None


def outline_corners(grey, mask):
    """Corners to track inside an outline (dilated 4 px), None if fewer than 5."""
    c = cv2.goodFeaturesToTrack(grey, 40, 0.01, 4, mask=cv2.dilate(mask.astype(np.uint8) * 255, np.ones((9, 9), np.uint8)))
    return None if c is None or len(c) < 5 else c


def skeleton_of(kp):
    """Bones (A, B) between the 21 hand points (base frame, NaN rows unknown): None with < 8 points."""
    bones = BONES[np.isfinite(kp[BONES]).all((1, 2))]
    return (kp[bones[:, 0]], kp[bones[:, 1]]) if np.isfinite(kp[:, 0]).sum() >= 8 and len(bones) else None


def outline_polys(contour):
    """The object outline as a list of polygons: HandObjectState.detection_contour_px may hold several pieces separated
    by the point (-1, -1) (4/11: an object split by the fingers, hammer head and handle; with the largest piece only the
    node saw part of the object). A single outline without separators works as before."""
    c = np.asarray(contour, np.int32).reshape(-1, 2)
    sep = np.flatnonzero((c[:, 0] < 0) & (c[:, 1] < 0))
    pieces = [q[(q[:, 0] >= 0) | (q[:, 1] >= 0)] for q in np.split(c, sep)]
    return [q for q in pieces if len(q) >= 3] or [c]


def seg_dist(P, A, B):
    """Distance of points P (N, 3) from the segments A -> B (M, 3): (N, M)."""
    P, A, B = (np.asarray(x, dtype=np.float64) for x in (P, A, B))
    AB = B - A
    length2 = (AB * AB).sum(1)
    dot = P @ AB.T - (A * AB).sum(1)
    t = np.clip(dot / np.maximum(length2, 1e-12), 0, 1)
    distance2 = (P * P).sum(1)[:, None] + (A * A).sum(1) - 2 * (P @ A.T)
    return np.sqrt(np.maximum(distance2 - 2 * t * dot + t * t * length2, 0))


def skeleton_clear(tips, axes, width, A, B, gap=None):
    """Whole gripper (both fingers pad -> FINGER_L back, palm bar) >= BONE_R + HAND_GAP (or gap) from the bones A -> B."""
    x, y, s = axes[:, :, 0], axes[:, :, 1], np.linspace(0, 1, 7)
    pts = [tips + side * 0.5 * width[:, None] * y - f * FINGER_L * x for side in (-1.0, 1.0) for f in s]
    pts += [tips - FINGER_L * x + f * 0.5 * width[:, None] * y for f in np.linspace(-1, 1, 7)]
    G = np.stack(pts, 1)
    ok = seg_dist(G.reshape(-1, 3), A, B).min(1).reshape(len(tips), -1).min(1) >= BONE_R + (HAND_GAP if gap is None else gap)
    if BODY_GAP > 0.0 and ok.any():
        # 10/12/2026 (v13: the Franka Hand's BODY on the person's thumb in GRIP, screwdriver / pen / hammer): its hull too (20.4 x
        # 6.4 cm, 3.7-12.9 cm behind the TCP, measured on the twin), sampled on a grid, >= BONE_R + BODY_GAP from the bones
        z = np.cross(x, y)
        ix = np.flatnonzero(ok)
        gx, gy, gz = np.meshgrid(np.linspace(-HAND_BOX_X[1], -HAND_BOX_X[0], 3), np.linspace(HAND_BOX_Y[0], HAND_BOX_Y[1], 7),
                                 np.linspace(HAND_BOX_Z[0], HAND_BOX_Z[1], 3), indexing='ij')
        loc = np.stack([gx.ravel(), gy.ravel(), gz.ravel()], 1)                   # (back along the approach, closing, height)
        Gb = (tips[ix, None] - loc[None, :, 0:1] * x[ix, None] + loc[None, :, 1:2] * y[ix, None] + loc[None, :, 2:3] * z[ix, None])
        ok[ix] = seg_dist(Gb.reshape(-1, 3), A, B).min(1).reshape(len(ix), -1).min(1) >= BONE_R + BODY_GAP
    return ok


def between_fingers(obj, centre, axes, depth, width):
    """Object points obj (base) held between the fingers of each candidate (centre, axes x approach / y closing).
    All candidates at once (4/11 night: the loop cost ~10 ms per choice); same test as the loop."""
    if not len(centre):
        return np.zeros(0, bool)
    q = np.matmul(obj, axes) - np.einsum('mk,mkj->mj', centre, axes)[:, None]
    sel = (q[..., 0] > depth[:, None] - FINGER_L) & (q[..., 0] < depth[:, None]) & (np.abs(q[..., 2]) < SLAB_Z)
    y = q[..., 1]
    n = sel.sum(1)
    inside = (sel & (np.abs(y) <= 0.5 * width[:, None])).sum(1)
    y_max = np.where(sel, y, -np.inf).max(1)
    y_min = np.where(sel, y, np.inf).min(1)
    with np.errstate(invalid='ignore', divide='ignore'):
        ok = ((inside >= MIN_IN) & (1.0 - inside / np.maximum(n, 1) <= MAX_OUT)
              & (np.abs(y_max + y_min) / np.maximum(width, 2e-3) <= CENTRE))
    return ok & (n > 0)


def voxels(points, voxel=0.01):
    """Centres of the occupied voxels (one int64 key per voxel: same set as np.unique(axis=0), ~10x faster)."""
    k = np.round(points / voxel).astype(np.int64) + (1 << 20)
    u = np.unique((k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2])
    return (np.column_stack([u >> 42, (u >> 21) & 0x1FFFFF, u & 0x1FFFFF]) - (1 << 20)) * voxel


def collisions(points, t, R, widths, depths, heights, finger_w=0.01, finger_l=0.06,
               approach_dist=0.05, voxel=0.01, thresh=0.01):
    """GraspNet model-free collision check (graspness_unofficial), numpy only.

    Grasp frame: x approach, y closing, z height. True = gripper volume hits the cloud."""
    pts = voxels(points, voxel)  # voxel downsample
    q = np.matmul(pts[None] - t[:, None], R)                    # (M, N, 3) in grasp frames
    w, d, h = widths[:, None] / 2, depths[:, None], heights[:, None] / 2
    x, y, z = q[..., 0], q[..., 1], q[..., 2]
    in_h = (z > -h) & (z < h)
    span = (y > -(w + finger_w)) & (y < w + finger_w)
    fingers = ((x > d - finger_l) & (x < d)
               & (((y > -(w + finger_w)) & (y < -w)) | ((y < w + finger_w) & (y > w))))
    bottom = (x <= d - finger_l) & (x > d - finger_l - finger_w) & span
    shift = (x <= d - finger_l - finger_w) & (x > d - finger_l - finger_w - approach_dist) & span
    hits = (in_h & (fingers | bottom | shift)).sum(1)

    # collision when the cloud fills more than thresh of the gripper volume (in voxels)
    volume = ((2 * finger_l * finger_w + (2 * w[:, 0] + 2 * finger_w) * (finger_w + approach_dist))
              * 2 * h[:, 0])
    return hits / (volume / voxel ** 3 + 1e-6) > thresh


def hand_frame_at(node, t):
    """Never reuse a D405 correction for another D455 detection or image."""
    raw = getattr(node, '_raw21', None)
    matched = getattr(node, '_multiview_hand', None)
    if (raw is not None and matched is not None and matched[0] is raw
            and abs(t - matched[1]) <= .05 and abs(t - matched[2]) <= .05):
        return raw[0], matched[3]
    return raw


def closing_clear(tips, axes, raw, t, wrist_radius, gap):
    """Check the swept volume of both fingers, including the space between them."""
    from franka_experiments.utils.grasp_rules import boxes
    if raw is None or not abs(t - raw[0]) <= 0.15 or not np.isfinite(raw[1][0]).all():
        return np.zeros(len(tips), dtype=bool)
    kp = raw[1][np.isfinite(raw[1]).all(1)]
    if len(kp) < 8:
        return np.zeros(len(tips), dtype=bool)
    radii = np.full(len(kp), BONE_R)
    radii[0] = max(wrist_radius, BONE_R)
    # Landmarks alone leave the middle of the palm empty. Sample the
    # metacarpals between the wrist and the four knuckles as well.
    knuckles = raw[1][[5, 9, 13, 17]]
    knuckles = knuckles[np.isfinite(knuckles).all(1)]
    if len(knuckles) < 2:
        return np.zeros(len(tips), dtype=bool)
    palm = kp[0] + np.arange(0.2, 1., 0.2)[:, None, None] * (knuckles - kp[0])
    kp = np.vstack((kp, palm.reshape(-1, 3)))
    radii = np.r_[radii, np.full(palm.size // 3, 0.012)]
    center, half = boxes(0.08)[1]
    # GraspNet axes are TCP z, y, -x. A full close sweeps the entire width.
    points = np.matmul(kp[None] - tips[:, None], axes)
    delta = np.abs(points - [center[2], 0., 0.]) - [half[2], center[1] + half[1], half[0]]
    distance = np.linalg.norm(np.maximum(delta, 0.), axis=2)
    return (distance >= radii + gap).all(axis=1)


def palm_side_ok(approaches, normal, max_angle, top_deg):
    """The same approach constraint for geometric selection and final publication."""
    side = approaches @ -normal > np.cos(max_angle)
    if top_deg > 0.0 and normal[2] / max(np.linalg.norm(normal), 1e-9) > -0.5:
        # A vertical approach to a cup handle need not align with the palm.
        side |= approaches[:, 2] < -np.cos(np.radians(top_deg))
    return side


# D405 body and bracket in the TCP frame, consistent with grasp_sim/mujoco_world.py.
# The FR3 hand rotates -45 degrees about link8 z and the TCP is 103.4 mm below the flange.
def d405_bounds(rotation, translation):
    to_hand = Rotation.from_euler('z', 45, degrees=True).as_matrix()
    optical = to_hand @ translation - np.array([0., 0., 0.1034])
    axes = to_hand @ rotation
    centre = optical + axes @ np.array([0.009, 0., -0.0115])
    half = np.abs(axes) @ np.array([0.021, 0.021, 0.0115])
    # Include the plate from the flange to the shelf, inset 25 mm from the lens.
    radius = np.linalg.norm(optical[:2])
    if not np.all(np.isfinite(centre)) or radius < 1e-6:
        raise ValueError('Invalid FR3 D405 mount calibration')
    radial = optical[:2] / radius
    plate = optical[:2] - 0.025 * radial
    span = 0.004 * np.abs(radial) + 0.022 * np.abs(radial[::-1])
    lo = np.minimum(centre - half, np.r_[plate - span, -0.1034])
    hi = np.maximum(centre + half, np.r_[plate + span, optical[2]])
    return lo, hi


def camera_collision(x, y, z, bounds):
    lo, hi = bounds
    m = CAM_MARGIN
    inside = ((x > lo[0] - m) & (x < hi[0] + m) & (y > lo[1] - m) & (y < hi[1] + m)
              & (z > lo[2] - m) & (z < hi[2] + m))
    return inside.sum(1) >= CAM_MIN_PTS


CAM_MARGIN = float(os.environ.get('GRASP_CAM_MARGIN_M', '0.008'))
CAM_MIN_PTS = 2
REFUSED_BY = ('', 'the D405 skeleton', 'the D455 skeleton', 'no object between the fingers', 'the hand surface', 'the palm side', 'a collision', 'the closing path')
MIN_DEPTH = float(os.environ.get('GRASP_MIN_DEPTH_M', '-0.01'))   # 10/12: a grasp made shallower: its depth (RL: 0.02 = the TCP the evaluator chose) at least this (-0.01: the TCP at most 3 cm back)


# 10/12/2026 (val11b-f: the Franka Hand's BODY on the person's thumb, 8.2 kN): the GraspNet volume covers the fingers and the hand
# between them only (the opening + 2 finger widths); the Franka Hand is 20.4 cm along the closing axis, 6.3 cm along the approach
# behind the finger roots (5.8 cm fingers incl. pads), 4.7 cm thick: its box too, + HAND_MARGIN
HAND_BOX_X = (-0.129, -0.037)   # 10/12 15:40: the twin's hull, measured in the TCP frame (was -0.121, -0.058)
HAND_BOX_Y = (-0.102, 0.102)
HAND_BOX_Z = (-0.032, 0.032)   # 10/12 15:40: the hull is 6.4 cm thick (was 4.7)
HAND_MARGIN = float(os.environ.get('GRASP_HAND_MARGIN_M', '0.008'))


def hand_body_hits(points, t, R, depths):
    """True where the cloud (1 cm voxels) is inside the Franka Hand's body box of each grasp (symmetric: both headings)."""
    q = np.matmul(points[None] - t[:, None], R)
    x = q[..., 0] - depths[:, None]
    m = HAND_MARGIN
    inside = ((x > HAND_BOX_X[0] - m) & (x < HAND_BOX_X[1] + m) & (q[..., 1] > HAND_BOX_Y[0] - m) & (q[..., 1] < HAND_BOX_Y[1] + m)
              & (q[..., 2] > HAND_BOX_Z[0] - m) & (q[..., 2] < HAND_BOX_Z[1] + m))
    return inside.sum(1) >= CAM_MIN_PTS


def camera_hits(points, t, R, depths, side, bounds):
    """GraspNet axes are TCP z, y, -x. A wrist flip reverses TCP x and y."""
    q = np.matmul(points[None] - t[:, None], R)
    return camera_collision(-side * q[..., 2], side * q[..., 1], q[..., 0] - depths[:, None], bounds)


class GraspPoseNode(Node):

    def __init__(self):
        super().__init__('grasp_pose')
        par = lambda n, v: self.declare_parameter(n, v).value
        cv2.setNumThreads(int(par('opencv_threads', 1)))
        self.max_width = float(par('max_gripper_width_m', 0.08))   # Franka hand
        self.finger_out = float(par('finger_out_m', 0.037))
        self.surface_gap = float(par('hand_surface_gap_m', 0.0))   # 10/12: the gripper this far from the hand's surface (D405 cloud near the palm); 0 = off   # 10/12: the Franka Hand's fingers out of its body (twin hull: 3.7 cm behind the TCP)
        self.check_open_w = float(par('hand_check_open_width_m', 0.08))   # 10/12: the hand check with the fingers this open (the Franka Hand comes down open)
        self.cam_check = bool(par('camera_collision_check', True)) and os.environ.get('GRASP_SIM_FEASIBLE', '0') == '1'   # 10/12: the D405 + mount + hand body in the collision check; GRASP_SIM_FEASIBLE=0 off (A/B)
        self.crop_m = float(par('crop_m', 0.25))                   # cloud around the object
        self.approach_thresh = np.radians(float(par('approach_thresh_deg', 60.0)))
        self.clearance = float(par('hand_clearance_m', 0.05))         # finger pads - hand landmarks
        self.finger_clearance = float(par('finger_clearance_m', 0.03))  # finger pads - hand surface (depth)
        self.hand_radius = float(par('hand_radius_m', 0.12))          # hand surface: cloud around the palm
        self.validity_s = float(par('grasp_validity_s', 0.3))         # GraspPose.valid_until - stamp
        self.keep_ratio = float(par('keep_ratio', 0.8))            # hysteresis on the choice
        self.palm_approach = np.radians(float(par('palm_approach_deg', 70.0)))
        self.palm_max_age_s = float(par('palm_max_age_s', 0.3))
        self.propagate_s = float(par('propagate_s', 1.0))  # republished (moved) up to this after its cycle's frame
        # 23/12/2026 (twin, 11566 republished grasps, SB: moved with the D455 palm they were 0.80 / 2.06 cm (p50 / p90) off the true
        # object, left where they were 0.06 / 0.51; the brain's pad is the median of these): republished in the same place until the
        # palm has moved by republish_still_m; 0 = as before. republish_flow False: not moved by the D405 flow either
        self.republish_still, self.republish_flow = float(par('republish_still_m', 0.0)), bool(par('republish_flow', True))
        self.gripper = bool(par('gripper_camera', True))           # D405 on the flange
        self.palms = deque(maxlen=60)  # (stamp, palm position) of HandState, for the moved grasp
        self.source = None             # (GraspPose, palm position at its stamp) of the last new grasp
        self.view = None               # D405 view of the last new grasp: grey, corners, outline, centre, stamp
        self.shift = None              # (stamp, object shift since that grasp as the D405 sees it)
        self.track_ms = deque(maxlen=100)
        self.period = 1.0 / float(par('max_rate_hz', 30.0))
        self.synchronous_selection = bool(par('synchronous_selection', False))
        # latency (4/11 night, the user: frame -> grasp to the bone): wake on a detection instead of polling, the D405 skeleton
        # started when the frame arrives (own thread), the grasp published before the outline set-up when no newer frame
        self.wake_on_detection = bool(par('wake_on_detection', False))
        self._wake = threading.Event()
        self.skeleton_async = bool(par('d405_skeleton_async', True))  # bag: skeleton 21 -> 2 ms in the step
        # 10/12/2026 twin lockstep (grasp_sim/lockstep_site/lockstep.py): no worker threads, the cycle runs in the node's tick
        # (_ls_tick), the skeleton and the selection in it, fixed random seeds: the same grasps on any PC
        self.lockstep = os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1'
        if self.lockstep:
            self.skeleton_async, self.synchronous_selection = False, True
            self._ls_last = -1e9
            # 10/12/2026: the cycle as a lockstep.Job: its grasps out ls_latency_s of simulated time after its frame (the real
            # node: one cycle of GPU, ~30-60 ms), meanwhile the twin goes on. 0 = in the tick (no parallelism)
            self.ls_latency = float(par('ls_latency_s', float(os.environ.get('GRASP_SIM_LS_GRASP_LATENCY_S', '0.04'))))
            self._ls_job = None
            try:
                import lockstep as _ls
                _ls.seed_torch()
                # the wall clock in the node's decisions (grasp_pose_rl: temporal memory stamp fallback, cut-frame runs): simulated time
                _ls.sim_time_in(self, *[sys.modules.get(n) for n in ('__main__', 'grasp_pose_base', 'grasp_pose_prior', 'grasp_pose_rl')])
            except ImportError:
                pass
        self._skel_cache, self._skel_busy, self._skel_cv = {}, None, threading.Condition()
        self.publish_first = bool(par('publish_first', False))
        self.crop_stride = max(1, int(par('crop_stride', 2)))  # bag: frame -> grasp 122 -> 99 ms with the async skeleton
        self.predict_s = float(par('predict_s', 0.0))  # republished grasp moved ahead with the palm velocity (0: off)
        self.yield_s = float(par('tracker_yield_s', 2.0))  # cycle pause after a frame the tracker skipped
        self.tracker_min_hz = float(par('tracker_min_hz', 0.0))  # 16/11: >0 = yield only under max(this, tracker_min_frac x camera rate); 0 = any skipped frame (default, as before)
        self.tracker_min_frac = float(par('tracker_min_frac', 0.67))  # and at least this fraction of the camera rate
        self.cam_stamps, self.tracked = deque(maxlen=90), deque(maxlen=90)  # main camera infos / tracker frames
        self.skipped_t = -np.inf  # newest main camera frame the tracker skipped

        poses = {}
        for name in ('camera_extrinsics', 'd405_extrinsics'):
            path = os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', name + '.yaml')
            if name == 'd405_extrinsics' and os.environ.get('FR3_D405_EXTRINSICS'):   # 16/11: diagnostic D405 mounts (twin only)
                path = os.environ['FR3_D405_EXTRINSICS']
            with open(path, 'r', encoding='utf-8') as file:
                e = yaml.safe_load(file)
            poses[name] = (e['parent_frame'], Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(),
                           np.array([e['translation'][k] for k in 'xyz']))
        self.base_frame = poses['camera_extrinsics'][0]
        self.link, *self.d405_on_link = poses['d405_extrinsics']          # D405 -> fr3_link8

        if self.link != 'fr3_link8':
            raise ValueError(f'D405 calibration must be relative to fr3_link8, got {self.link}')
        self.camera_bounds = d405_bounds(*self.d405_on_link)
        self.bridge, self.K = CvBridge(), None
        self.frames = deque(maxlen=20)  # D405 (colour, depth), last 0.6 s
        self.detection = None    # stamp of the last Hands23 detection run
        self.obj = self.ee = None
        self.hands, self.normals = deque(maxlen=30), deque(maxlen=30)  # last 1 s: landmarks, (stamp, palm normal)
        self.last = None  # (tip, approach) of the published grasp, base frame
        self.recent = deque(maxlen=10)  # (tip, approach) of the last frames that gave a grasp
        self.lock = threading.Lock()

        self.pub = self.create_publisher(GraspPose, '/handover/grasp_pose', 10)
        self.create_subscription(CameraInfo, '/camera/camera/aligned_depth_to_color/camera_info',
                                 lambda m: self.cam_stamps.append(stamp(m)), qos_profile_sensor_data)
        if self.gripper:  # the hand skeleton on the D405 frame itself (MediaPipe)
            self.sync = ApproximateTimeSynchronizer(
                [Subscriber(self, Image, '/d405/d405' + topic, qos_profile=qos_profile_sensor_data)
                 for topic in ('/color/image_raw', '/aligned_depth_to_color/image_raw')], queue_size=2, slop=0.02)
            self.sync.registerCallback(self.on_frame)
            self.create_subscription(CameraInfo, '/d405/d405/aligned_depth_to_color/camera_info',
                                     self.on_info, qos_profile_sensor_data)
            self.hands_d405 = mp.solutions.hands.Hands(
                static_image_mode=bool(par('d405_static_hand', True)), max_num_hands=2,
                model_complexity=int(par('d405_hand_model_complexity', 1)))
            self._skel_complexity = int(self.get_parameter('d405_hand_model_complexity').value)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(HandObjectState, '/handover/hand_object', self._on_obj, 10)
        self.create_subscription(HandTrackingFiltered, '/handover/hand_tracking_filtered',
                                 self.hands.append, 10)
        self.create_subscription(HandoverDistance, '/handover/distance', lambda m: self._set('ee', m), 10)
        self.create_subscription(HandState, '/handover/hand_state', self.on_palm, 10)
        # 10/12/2026 (the user: "use the tracker for the thumb and the fingers, the D405 to confirm"): the main camera tracker's 21
        # hand points (HandTrackingRaw.hand_points, base frame), checked with skeleton_clear beside the D405's own skeleton
        self.closing_wrist_radius = float(par('closing_wrist_radius_m', 0.0))
        self.d455_gap = float(par('d455_skeleton_gap_m', 0.0))   # 0 = off
        self.reach_wrist = float(par('reach_wrist_m', 0.0))   # 10/12 v33: wrists beyond this from the shoulder rank lower; 0 = off
        self.hand_far = float(par('hand_far_m', 0.0))
        self.thumb_gap = float(par('thumb_gap_m', 0.0))   # 10/12 v34: the D455 thumb vs the hand's body and link 7; 0 = off   # 10/12 v33: candidates nearer the D455 skeleton rank lower (ranking only); 0 = off
        self._raw21 = None
        if self.d455_gap > 0.0 or self.closing_wrist_radius > 0.0:
            from franka_thales_msgs.msg import HandTrackingRaw as _HTR
            self.create_subscription(_HTR, '/handover/hand_tracking_raw', self.on_raw21, 10)
        self.create_subscription(HandTrackingRaw, '/handover/hand_tracking_raw',
                                 lambda m: self.tracked.append(stamp(m)), 30)

        self.stats = dict.fromkeys(
            ('cycles', 'no object', 'no d405 object', 'd405', 'no grasp', 'filtered', 'near hand', 'palm side',
             'collision', 'off object', 'published', 'newest frame', 'moved', 'moved d405', 'yield', 'skeleton',
             'skeleton cached'), 0)
        self.ages = []  # (frame age when the cycle starts, when the grasp is published, of the published pose) [s]
        self.t_parts, self.t_select = deque(maxlen=400), deque(maxlen=400)  # step / selector timings (4/11 night)
        self.t_pub = {}
        self.create_timer(5.0, self.log_stats)
        self.stop = threading.Event()
        # 15/11 (the nets' protocol in our framework): point-cloud nets get the GraspNet workspace (the object's box + this margin, as
        # get_workspace_mask) instead of the whole 0.25 m crop (hand and forearm in it); 0 = off. And grasps leaving less than
        # width_margin_m of the gripper's opening go last (on 7-7.5 cm cups at the 8 cm opening the object slipped); 0 = off
        self.pc_ws_m = float(par('pc_workspace_m', 0.0))
        self.width_margin = float(par('width_margin_m', 0.0))
        self.tcp_at_depth = float(par('tcp_at_depth', 1.0))
        # 15/11 (the user: the wrist must not spin to grasp an object in front of it): score x (1 - rot_pref x turn / 90 deg), the
        # turn from the present TCP orientation to the grasp's, at least x 0.05. 0 = off
        self.rot_pref = float(par('rot_pref', 0.0))
        # 16/11: score x (1 - centroid_pref x d / 3 cm), d = distance of the object's centre from the grasp's closing line (Dex-Net's
        # torque argument), at least x 0.05; 0 = off
        self.centroid_pref = float(par('centroid_pref', 0.0))
        # the grasps come from the subclass (grasp_pose_rl.py: rules + evaluator), which also starts the cycle
        self.backend = None
        # 12/12: one log line here, as the old backend's start-up log: in the twin's lockstep every /rosout message is part of the
        # schedule, and a missing one shifted the runs (bisected: with it, the same hand-overs as the reference run RU)
        self.get_logger().info('grasp backend: initialising FR3 policy and evaluator')
        if getattr(self, 'skeleton_async', False) and getattr(self, 'gripper', None):
            threading.Thread(target=self._skeleton_worker, daemon=True).start()

    def log_stats(self):
        if self.backend is not None and self.stats['cycles']:
            a = 1e3 * np.median(self.ages, axis=0) if self.ages else None
            age = (f', frame age at cycle start / at publish {a[0]:.0f} / {a[1]:.0f} ms, published pose {a[2]:.0f} ms'
                   if self.ages else '')
            if self.ages:
                age += f', source age p95 {1000 * np.percentile(np.asarray(self.ages)[:, 1], 95):.0f} ms'
            if self.t_parts:
                tp = np.median(self.t_parts, axis=0)
                age += f', D405 skeleton {tp[0]:.0f} ms, backend {tp[1]:.0f} ms, step prelude {tp[2]:.0f} ms'
            if self.t_select:
                age += f', job -> published {np.median(self.t_select):.0f} ms'
            if self.t_pub:
                age += ' (' + ', '.join(f'{k} {np.median(v):.0f}' for k, v in self.t_pub.items()) + ')'
                self.t_pub = {}
            self.t_parts.clear(); self.t_select.clear()
            age += f', D405 tracking {np.median(self.track_ms):.1f} ms' if self.track_ms else ''
            self.get_logger().info('last 5 s: ' + ', '.join(f'{k} {v}' for k, v in self.stats.items()) + age)
        self.stats, self.ages = dict.fromkeys(self.stats, 0), []

    def _set(self, key, msg):
        with self.lock:
            setattr(self, key, msg)

    def _on_obj(self, msg):
        self._set('obj', msg)
        self._wake.set()  # wake_on_detection: the worker starts on a new detection at once (4/11 night: ~16 ms of polling)

    def on_frame(self, rgb, depth):
        with self.lock:
            self.frames.append((rgb, depth))
            obj = self.obj
        if self.skeleton_async and obj is not None and obj.object_present and obj.gripper_camera:
            with self._skel_cv:
                self._skel_next = rgb
                self._skel_cv.notify()

    def _skeleton_worker(self):
        """d405_skeleton_async: MediaPipe on the newest D405 frame as soon as it arrives (own instance), cached by stamp."""
        hands = mp.solutions.hands.Hands(static_image_mode=True, max_num_hands=2,
                                         model_complexity=self._skel_complexity)
        while rclpy.ok() and not self.stop.is_set():
            with self._skel_cv:
                self._skel_cv.wait_for(lambda: getattr(self, '_skel_next', None) is not None or self.stop.is_set(), 0.5)
                rgb, self._skel_next = getattr(self, '_skel_next', None), None
                if rgb is None:
                    continue
                self._skel_busy = stamp(rgb)
            found = hands.process(self.bridge.imgmsg_to_cv2(rgb, 'rgb8')).multi_hand_landmarks
            with self._skel_cv:
                self._skel_cache[stamp(rgb)] = found
                for k in sorted(self._skel_cache)[:-10]:
                    del self._skel_cache[k]
                self._skel_busy = None
                self._skel_cv.notify_all()

    def _landmarks(self, rgb):
        """MediaPipe hands of the frame being processed: from the async worker when it has (or is finishing) this
        frame, else computed here."""
        t = getattr(self, '_frame_stamp', None)
        if self.skeleton_async and t is not None:
            with self._skel_cv:
                self._skel_cv.wait_for(lambda: t in self._skel_cache or self._skel_busy != t, 0.05)
                if t in self._skel_cache:
                    self.stats['skeleton cached'] = self.stats.get('skeleton cached', 0) + 1
                    return self._skel_cache[t]
        return self.hands_d405.process(rgb).multi_hand_landmarks

    def track(self, rgb_msg, depth_msg):
        """Shift of the object since the last cycle's frame as the D405 sees it: median Lucas-Kanade flow of corners
        inside the outline, depth of the moved outline in the new frame, D405 pose of each frame (the arm may move).
        17/10, D405 bag, 2722 pairs of detections 0.15-1.0 s apart, error on the object centre of the later one:
        moved with the main camera palm 11 / 58 mm (median / p90), not moved 6 / 31 mm, D405 flow 1 / 8 mm."""
        if not self.republish_flow:
            return
        view, t = self.view, stamp(rgb_msg)
        if (view is None or not 0.0 < t - view['t'] <= self.propagate_s or self.K is None
                or (self.shift is not None and t - self.shift[0] < 0.06)):  # every other frame: 15 Hz is enough
            return
        t0 = time.perf_counter()
        pose = self.d405_pose(rgb_msg.header.stamp)
        if pose is None:
            return
        grey = cv2.cvtColor(self.bridge.imgmsg_to_cv2(rgb_msg, 'rgb8'), cv2.COLOR_RGB2GRAY)
        moved = flow_shift(view['grey'], grey, view['corners'])
        if moved is None:
            return
        depth = self.bridge.imgmsg_to_cv2(depth_msg)  # outline_centre reads only the outline pixels
        c = outline_centre(view['mask'], depth, *pose, self.K, moved, 1e-3 if depth_msg.encoding == '16UC1' else 1.0)
        if c is not None:
            self.shift = (t, c - view['centre'])
        self.track_ms.append(1e3 * (time.perf_counter() - t0))

    def tracker_behind(self):
        """True within yield_s of a main camera frame older than the tracker's newest output but missing from it."""
        with self.lock:
            cams, done = list(self.cam_stamps), np.array(self.tracked)
        if not len(done) or not cams:
            return False
        # 16/11 KUKA lab (D455 at 60 Hz, run 144722): the tracker runs ~50 of the 60 frames by design, so "a frame skipped" was always
        # true, the cycle waited all the time (149 of 149 cycles) and the grasp command got 18 poses in 40 s, no descent. With
        # tracker_min_hz > 0 the tracker is "behind" only when its own rate over the last second falls under that (the 30 Hz pipeline's floor)
        if self.tracker_min_hz > 0.0:
            rec = done[done > done[-1] - 1.0]
            hz = (len(rec) - 1) / max(float(rec[-1] - rec[0]), 1e-3) if len(rec) >= 3 else 0.0
            # compromise (the user, 16/11): at 60 Hz the tracker keeps >= 2/3 of the camera (40 Hz), at 30 Hz the 27 Hz floor
            cr = np.array(cams)[np.array(cams) > cams[-1] - 1.0]
            cam_hz = (len(cr) - 1) / max(float(cr[-1] - cr[0]), 1e-3) if len(cr) >= 3 else 0.0
            if hz < max(self.tracker_min_hz, self.tracker_min_frac * cam_hz):
                self.skipped_t = max(self.skipped_t, float(done[-1]))
            return cams[-1] - self.skipped_t < self.yield_s
        for t in cams:
            if t < done[-1] and np.abs(done - t).min() > 1e-3:
                self.skipped_t = max(self.skipped_t, t)
        return cams[-1] - self.skipped_t < self.yield_s

    def _shift_clear(self, p, orientation, t):
        """A new hand frame can invalidate a previously checked closing path."""
        if self.closing_wrist_radius <= 0.0:
            return True
        q = orientation
        tcp = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        axes = np.column_stack((tcp[:, 2], tcp[:, 1], -tcp[:, 0]))
        ok = closing_clear(p[None], axes[None], hand_frame_at(self, t), t, self.closing_wrist_radius, self.d455_gap)
        return bool(ok[0])

    def _palm_move(self, d):
        """The palm's displacement a republished grasp follows (republish_still_m)."""
        return np.zeros(3) if float(np.linalg.norm(d)) < self.republish_still else d

    def on_palm(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        n = np.array([msg.palm_normal.x, msg.palm_normal.y, msg.palm_normal.z])
        if msg.geometry_ok and np.linalg.norm(n) > 0.5:
            self.normals.append((t, n / np.linalg.norm(n)))
        if not msg.position_valid:
            return
        palm = np.array([msg.palm_position.x, msg.palm_position.y, msg.palm_position.z])
        self.palms.append((t, palm))
        source = self.source
        if source is None or (source[1] is None and self.shift is None):
            return
        src, palm0 = source
        if not 0.0 < t - (src.header.stamp.sec + 1e-9 * src.header.stamp.nanosec) <= self.propagate_s:
            return
        out = GraspPose(source_stamp=src.source_stamp, width=src.width, score=src.score, confidence=src.confidence,
                        gripper_camera=src.gripper_camera)   # 10/12: the camera lock goes with it
        out.header.frame_id, out.header.stamp = src.header.frame_id, msg.header.stamp
        out.pose.orientation = src.pose.orientation
        shift = self.shift  # the object as the D405 sees it (track), else the main camera palm
        d405 = shift is not None and abs(shift[0] - t) <= 0.1
        if not d405 and palm0 is None:
            return
        move = shift[1] if d405 else self._palm_move(palm - palm0)
        self.stats['moved d405'] += d405
        p = np.array([src.pose.position.x, src.pose.position.y, src.pose.position.z]) + move
        if self.predict_s > 0.0 and msg.velocity_valid:  # where the hand will be: palm velocity x (age + predict_s), <= 3 cm
            v = np.array([msg.palm_velocity.x, msg.palm_velocity.y, msg.palm_velocity.z])
            lead = v * (max(0.0, self.get_clock().now().nanoseconds * 1e-9 - t) + self.predict_s)
            p = p + lead * min(1.0, 0.03 / max(np.linalg.norm(lead), 1e-9))
        if not self._shift_clear(p, out.pose.orientation, t):
            return
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, p)
        out.valid_until.sec, out.valid_until.nanosec = divmod(int((t + self.validity_s) * 1e9), 1_000_000_000)
        self.pub.publish(out)
        self.stats['moved'] += 1

    def on_info(self, msg):
        if msg.k[0] > 0.0:
            self.K = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def d405_pose(self, stamp):
        """D405 -> base at stamp (TF base -> fr3_link8, d405_extrinsics.yaml); None without TF."""
        try:
            tf = self.tf.lookup_transform(self.base_frame, self.link, Time.from_msg(stamp)).transform
        except TransformException:
            return None
        q, p = tf.rotation, tf.translation
        R_link = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        R, t = self.d405_on_link
        return R_link @ R, R_link @ t + np.array([p.x, p.y, p.z])

    # ---------------------------------------------------------------- worker
    def start_workers(self):
        if self.lockstep:
            self.create_timer(0.001, self._ls_tick)
            return
        threading.Thread(target=self.worker, daemon=True).start()
        if self.skeleton_async and self.gripper:
            threading.Thread(target=self._skeleton_worker, daemon=True).start()
        threading.Thread(target=self.selector, daemon=True).start()

    def _ls_tick(self):
        """Lockstep: one worker cycle at a new detection (wake_on_detection) or every period of simulated time."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._ls_job is not None and self._ls_job.running:
            self._ls_job.collect()
            return   # the messages of the job's time first (next tick), then a new cycle
        if not ((self.wake_on_detection and self._wake.is_set()) or now - self._ls_last >= self.period - 1e-6):
            return
        self._wake.clear()
        self._ls_last = now
        if self.ls_latency <= 0.0:
            self.worker_once()
            return
        if self._ls_job is None:
            import lockstep as _ls
            self._ls_job = _ls.Job(self, self.ls_latency)
        self._ls_job.start(self.worker_once)

    def worker(self):
        while rclpy.ok() and not self.stop.is_set():
            t0 = time.monotonic()
            self.worker_once()
            if self.wake_on_detection:
                self._wake.wait(max(0.0, self.period - (time.monotonic() - t0)))
                self._wake.clear()
            else:
                time.sleep(max(0.005, self.period - (time.monotonic() - t0)))

    def worker_once(self):
        if True:
            with self.lock:
                obj, ee = self.obj, self.ee

            self.stats['cycles'] += 1
            present = obj is not None and obj.object_present
            own = present and obj.gripper_camera and len(obj.detection_contour_px) >= 6
            self.stats['no object'] += not present
            self.stats['no d405 object'] += present and not own
            behind = own and self.tracker_behind()  # the tracker first (yield)
            self.stats['yield'] += behind
            if own and not behind and self.K is not None:
                try:
                    job = self.frame(obj)
                    if job is not None:
                        self.step(*job, obj, ee)
                except Exception as error:
                    self.get_logger().warn(f'grasp step failed: {error}', throttle_duration_sec=5.0)

    def selector(self):
        while rclpy.ok() and not self.stop.is_set():
            if not self.job_ready.wait(0.5):
                continue
            self.job_ready.clear()
            job, self.job = self.job, None
            if job is not None:
                try:
                    self.publish(*job)
                except Exception as error:
                    self.get_logger().warn(f'grasp choice failed: {error}', throttle_duration_sec=5.0)

    def frame(self, obj):
        """(colour, depth, outline) for the cycle, for a Hands23 detection not run yet: the newest D405 frame with the
        detection outline moved there by the optical flow (the detection frame is ~0.27 s old by then: Hands23 +
        outline), else the detection frame with its outline."""
        det = obj.detection_stamp.sec + 1e-9 * obj.detection_stamp.nanosec
        if det == self.detection:
            return None
        with self.lock:
            pair = next((f for f in reversed(self.frames) if abs(stamp(f[0]) - det) < 1e-3), None)
            newest = self.frames[-1] if self.frames else None
        if pair is None:
            return None
        self.detection = det
        contour = np.array(obj.detection_contour_px, np.int32).reshape(-1, 2)
        if newest is None or stamp(newest[0]) - det < 0.02:
            return (*pair, contour)
        grey0, grey1 = (cv2.cvtColor(self.bridge.imgmsg_to_cv2(f[0], 'rgb8'), cv2.COLOR_RGB2GRAY) for f in (pair, newest))
        mask = np.zeros(grey0.shape, np.uint8)
        cv2.fillPoly(mask, outline_polys(contour), 1)
        corners = outline_corners(grey0, mask)
        moved = None if corners is None else flow_shift(grey0, grey1, corners)
        if moved is None:
            return (*pair, contour)
        self.stats['newest frame'] += 1
        sep = (contour[:, 0] < 0) & (contour[:, 1] < 0)
        shifted = np.round(contour + moved).astype(np.int32)
        shifted[sep] = -1  # the separators between pieces stay
        return (*newest, shifted)

    def step(self, rgb_msg, depth_msg, contour, obj, ee):
        """One grasp cycle on a D405 frame with its object outline; hand landmarks of that frame. Nothing without TF."""
        _tp = time.monotonic()
        t = stamp(depth_msg)
        hand = min(list(self.hands), key=lambda m: abs(stamp(m) - t), default=None)
        if abs(stamp(obj) - t) > 0.5:
            return
        pose = self.d405_pose(depth_msg.header.stamp)
        if pose is None:
            return
        R, t_cam = pose  # D405 -> base

        depth = self.bridge.imgmsg_to_cv2(depth_msg).astype(np.float32)
        if depth_msg.encoding == '16UC1':
            depth *= 1e-3

        # crop around the object (+-crop_m) and back-project it; centre of the outline in its frame (the published
        # centroid follows the newest palm)
        fx, fy, cx, cy = self.K
        h, w = depth.shape
        mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(mask, outline_polys(contour), 1)
        vv, uu = np.nonzero(mask & (depth > 0.07))  # 0.07 m: D405 minimum range
        if len(uu) < 30:
            return
        z_c = float(np.median(depth[vv, uu]))
        c_cam = np.array([(uu.mean() - cx) * z_c / fx, (vv.mean() - cy) * z_c / fy, z_c])
        centre = R @ c_cam + t_cam
        r = int(self.crop_m * fx / c_cam[2])
        u_c, v_c = int(fx * c_cam[0] / c_cam[2] + cx), int(fy * c_cam[1] / c_cam[2] + cy)
        u0, u1, v0, v1 = max(0, u_c - r), min(w, u_c + r), max(0, v_c - r), min(h, v_c + r)
        if u1 - u0 < 8 or v1 - v0 < 8:
            return

        zc = depth[v0:v1, u0:u1]
        keep_c = (zc > 0.07) & (np.abs(zc - c_cam[2]) < self.crop_m)
        image_region = np.zeros((h, w), bool)  # the same pixels as before, without going through the points
        image_region[v0:v1, u0:u1] = keep_c & (mask[v0:v1, u0:u1] > 0)
        k = self.crop_stride  # crop_stride 2 (4/11 night): a quarter of the points for the checks; the backend has the image
        v, u = np.mgrid[v0:v1:k, u0:u1:k]
        z = zc[::k, ::k]
        keep = keep_c[::k, ::k]
        u, v, z = u[keep], v[keep], z[keep]
        points = np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z]).astype(np.float32)
        region = mask[v, u].astype(bool)
        if region.sum() < 30 // (k * k):
            return
        self.stats['d405'] += 1

        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, 'rgb8')
        t_start = self.get_clock().now().nanoseconds * 1e-9 - t
        if not self.observation_ready(image_region):
            self.stats['no grasp'] += 1
            return
        # hand skeleton of that frame (21 points, >= 8 with depth) on the D405 frame itself (the main camera
        # calibration differs by ~5 cm on the same hand, 17/10), else the hand surface: cloud around the palm
        # outside the object region (fingers in any pose). Before the backend (4/11): the RL backend removes the finger
        # pixels from the filled object outline (a hammer in the fist: the outline closed over the fingers)
        _t0 = time.monotonic()
        self._t_prelude = 1e3 * (_t0 - _tp)
        self._frame_stamp = stamp(rgb_msg)
        self._kp_now = None
        skeleton = self.d405_skeleton(rgb, depth, self.K, R, t_cam, image_region)
        self._skeleton_now = skeleton
        _t1 = time.monotonic()
        if hasattr(self.backend, 'T_wc'):   # 15/11: nets trained in a z-up world (M2T2): the camera pose in the base, the 'table' = the hand under the object
            T_wc = np.eye(4)
            T_wc[:3, :3], T_wc[:3, 3] = R, t_cam
            self.backend.T_wc, self.backend.z0 = T_wc, float(np.percentile((points @ R.T + t_cam)[:, 2], 5)) if len(points) else 0.0
        if hasattr(self.backend, 'stamp'):   # 15/11: policies with memory (GenH2R: point flow over 0.13 s steps): the frame time
            self.backend.stamp = t
        if getattr(self.backend, 'policy', False):   # 15/11: closed-loop handover policy (GenH2R): the next hand target, not a grasp
            self._policy_step(rgb, depth, image_region, depth_msg, t)
            return
        depth_in = depth
        if self.pc_ws_m > 0.0 and getattr(self, 'backend_name', '') in ('graspnet', 'gsnet', 'cgn', 'm2t2', 'graspgen', 'edge') and region.any():
            P_obj = points[region]
            lo, hi = P_obj.min(0) - self.pc_ws_m, P_obj.max(0) + self.pc_ws_m
            vv_, uu_ = np.nonzero(depth > 0.07)
            zz_ = depth[vv_, uu_]
            Pc = np.column_stack([(uu_ - self.K[2]) * zz_ / self.K[0], (vv_ - self.K[3]) * zz_ / self.K[1], zz_])
            inside = np.all((Pc >= lo) & (Pc <= hi), axis=1)
            depth_in = np.zeros_like(depth)
            depth_in[vv_[inside], uu_[inside]] = depth[vv_[inside], uu_[inside]]
        g = self.backend(rgb, depth_in, self.K, image_region)
        # The backend may have matched the D455 bones to the D405 skin.
        skeleton = self._skeleton_now
        if g is not None and len(g.get('score', [])):
            # 10/12/2026 17:35 (v25: centroid_pref and width_margin multiplied the published score: 39 % re-offers under the 0.35 rule):
            # the evaluator's own score is kept and published; the preferences only change the ranking
            g['score_eval'] = np.asarray(g['score'], dtype=float).copy()
        if g is not None and self.centroid_pref > 0.0 and len(g['score']) and region.any():
            co = np.median(points[region], axis=0)                       # object centre, camera frame
            dv = co[None, :] - np.asarray(g['t'])
            yax = np.asarray(g['R'])[:, :, 1]
            perp = dv - np.sum(dv * yax, axis=1)[:, None] * yax
            # 10/12/2026 v33 (closings on the edge: twin failures at 0.93-1.0 of the object's half size off its centre, held
            # grasps 0.73): on an elongated object (screwdriver, pen, hammer, bottle) the position ALONG it is free (the KUKA takes
            # the far end, away from the fist): only the offset across its main axis counts
            op = points[region][::max(1, int(region.sum()) // 800)]
            if len(op) > 20:
                ev, evec = np.linalg.eigh(np.cov((op - co).T))
                if ev[-1] > 4.0 * max(ev[-2], 1e-9):
                    a = evec[:, -1]
                    perp = perp - np.sum(perp * a, axis=1)[:, None] * a
            dist = np.linalg.norm(perp, axis=1)
            g['score'] = np.asarray(g['score']) * np.clip(1.0 - self.centroid_pref * dist / 0.03, 0.05, 1.0)
        if g is not None and self.rot_pref > 0.0 and len(g['score']):
            Rl = self.d405_on_link[0]                       # D405 -> fr3_link8 rotation
            c45 = np.cos(-np.pi / 4); s45 = np.sin(-np.pi / 4)
            C = Rl.T @ np.array([[c45, -s45, 0.0], [s45, c45, 0.0], [0.0, 0.0, 1.0]])   # present TCP axes in the D405 frame
            A = np.asarray(g['R'])
            Rt_ = np.stack([np.cross(A[:, :, 1], A[:, :, 0]), A[:, :, 1], A[:, :, 0]], axis=2)   # TCP convention: z approach, y closing
            cos1 = (np.einsum('nij,ij->n', Rt_, C) - 1.0) / 2.0
            cos2 = (np.einsum('nij,ij->n', Rt_ * np.array([-1.0, -1.0, 1.0]), C) - 1.0) / 2.0
            ang = np.arccos(np.clip(np.maximum(cos1, cos2), -1.0, 1.0))
            g['score'] = np.asarray(g['score']) * np.clip(1.0 - self.rot_pref * ang / (np.pi / 2), 0.05, 1.0)   # >= 0: still lockable
        if g is not None and self.width_margin > 0.0 and len(g['score']):
            g['score'] = np.where(np.asarray(g['width']) > self.max_width - self.width_margin, 0.25 * np.asarray(g['score']), g['score'])   # still >= 0: lockable when nothing else
        self.t_parts.append((1e3 * (_t1 - _t0), 1e3 * (time.monotonic() - _t1), getattr(self, '_t_prelude', 0.0)))  # 4/11 night: where the latency goes
        if g is None:
            self.stats['no grasp'] += 1
            return
        # on the object, from the robot side, within the gripper opening (collisions: CPU thread)
        source = (np.array([ee.ee_control_point.x, ee.ee_control_point.y, ee.ee_control_point.z])
                  if ee is not None and ee.valid else np.array([0.0, 0.0, 0.5]))
        approach = R.T @ (centre - source)
        approach /= max(np.linalg.norm(approach), 1e-9)
        known_gap = getattr(self, 'known_gap', 0.045)
        gap = cKDTree(points[region]).query(g['t'], distance_upper_bound=max(0.045, known_gap))[0]
        ok = (((gap < 0.02) & (g['R'][:, :, 0] @ approach > np.cos(self.approach_thresh)) | (gap < known_gap) & self._known_place(g))
              & (g['width'] <= self.max_width))
        g = {k: val[ok] for k, val in g.items()}
        if not len(g['score']):
            self.stats['filtered'] += 1
            return

        self.stats['skeleton'] += skeleton is not None
        hand_surface = np.zeros((0, 3))
        # 10/12/2026 17:35 (the user: "use the tracker, the D405 and the segmentation to know where the thumb and the fingers are";
        # v23-v24: the closings on the thumb the D405 skeleton did not have): the hand's surface (the cloud near the palm, not the
        # object) always, not only without a skeleton; publish checks the gripper against it too (surface_gap)
        if hand is not None and (skeleton is None or getattr(self, 'surface_gap', 0.0) > 0.0):
            mcp = [[p.x, p.y, p.z] for i, (p, s) in enumerate(zip(hand.positions, hand.landmark_state))
                   if i and s in TRACKED]
            if mcp:
                palm = R.T @ (np.mean(mcp, 0) - t_cam)
                near = ~region & (np.linalg.norm(points - palm, axis=1) < self.hand_radius)
                hand_surface = points[near][::max(1, int(near.sum()) // 400)] @ R.T + t_cam
        self._job_t = time.monotonic()
        job = (depth_msg, pose, g, hand, hand_surface, points, region, skeleton, t_start,
               (cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), image_region, depth))
        if self.synchronous_selection:
            self.publish(*job)
        else:
            self.job = job
            self.job_ready.set()

    def observation_ready(self, region):
        return True

    def on_raw21(self, msg):
        if len(msg.hand_points) == 21 and msg.header.frame_id in ('base', 'fr3_link0', ''):
            kp = np.array([[p.x, p.y, p.z] for p in msg.hand_points], float)
            kp[~np.isfinite(kp).all(1)] = np.nan
            self._raw21 = (stamp(msg), kp)

    def d405_skeleton(self, rgb, depth, K, R, t_cam, region):
        """Skeleton of the hand nearest the object on a D405 frame: MediaPipe, 5x5 median depth, a depth > 10 cm
        from the hand median takes the median (as the tracker), D405 pose of that frame."""
        found = self._landmarks(rgb)
        if not found:
            return None
        h, w = depth.shape
        fx, fy, cx, cy = K
        obj = np.argwhere(region)[::max(1, int(region.sum()) // 200), ::-1]  # object pixels (u, v)
        uv = min((np.array([[p.x * w, p.y * h] for p in lm.landmark]) for lm in found),
                 key=lambda a: np.linalg.norm(a[:, None] - obj[None], axis=2).min())
        z = np.full(21, np.nan)
        for i, (u, v) in enumerate(np.round(uv).astype(int)):
            if 0 <= u < w and 0 <= v < h:
                patch = depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3]
                patch = patch[patch > 0.07]
                z[i] = np.median(patch) if patch.size else np.nan
        if not np.isfinite(z).any():
            return None
        med = np.nanmedian(z)
        z = np.where(np.abs(z - med) > 0.10, med, z)
        cam = np.column_stack([(uv[:, 0] - cx) * z / fx, (uv[:, 1] - cy) * z / fy, z])
        self._kp_now = cam @ R.T + t_cam   # 5/12: the 21 points themselves (base frame) for the hand-aware candidates
        return skeleton_of(self._kp_now)

    def _known_place(self, g):
        """The candidates whose place in the object comes from its surface over several views, not from the points of this frame (the level grasps
        across a standing can, rules_body: at its middle, of which the D405 over it sees only the top): on the object within known_gap, no closer."""
        known = getattr(self, '_known_src', None)
        return np.isin(g['src'], known) if known is not None and len(known) and 'src' in g else np.zeros(len(g['score']), bool)

    def _collision_free(self, points, g, ok, tips, axes):
        """Free grasps among ok, checked in score order 64 at a time down to the first free one, plus the
        candidates that may keep the previous grasp: the same choice as checking them all."""
        scores, free, checked = g['score'], np.zeros(len(ok), bool), np.zeros(len(ok), bool)
        self._cam_locked = set()
        # the 1 cm voxels of collisions(), once per choice; every 4th pixel of the crop (~3 mm apart at the D405 range) fills
        # the same voxels (4/11 night: the whole crop took 10-20 ms)
        points = voxels(points[::max(1, 4 // self.crop_stride ** 2)])

        def check(c):
            # 10/12/2026 (twin A/B: the can grasped 6-7 cm under its top, the Franka Hand's body on the can's top every time; the
            # twin's Franka Hand collision hull starts 3.7 cm behind the TCP): the GraspNet volume with the fingers as long as they
            # stick out of the hand (finger_out_m), not 6 cm
            free[c] = ~collisions(points, g['t'][c], g['R'][c], g['width'][c], g['depth'][c], g['height'][c], finger_l=self.finger_out)
            if getattr(self, 'cam_check', False) and free[c].any():
                # 10/12: the Franka Hand's body and the D405 + mount (hand_body_hits, camera_hits). val12a: 1363 + 2997 candidates
                # out (the hand body / the camera on the top of a wide object when the fingers go in 5-6 cm): a grasp that would hit
                # is first made shallower, 1-3 cm back along its approach (the fingers still >= MIN_DEPTH on the object), the
                # first clear depth kept; out only if none is
                cb = c[free[c]]
                def clear(ix, dep):
                    hb_ = hand_body_hits(points, g['t'][ix], g['R'][ix], dep)
                    ca_ = camera_hits(points, g['t'][ix], g['R'][ix], dep, 1.0, self.camera_bounds)
                    cb_ = camera_hits(points, g['t'][ix], g['R'][ix], dep, -1.0, self.camera_bounds)
                    return ~hb_ & ~(ca_ & cb_)
                ok_now = clear(cb, g['depth'][cb])
                fixed = self._known_place(g)[cb]     # 23/12: not across a round body: 2-3 cm before its axis the fingers squeeze it out
                for back in (0.01, 0.02, 0.03):
                    todo = cb[~ok_now & ~fixed]
                    if not len(todo):
                        break
                    dep = g['depth'][todo] - back
                    can = dep >= MIN_DEPTH
                    if not can.any():
                        continue
                    td = todo[can]
                    good = clear(td, dep[can]) & ~collisions(points, g['t'][td], g['R'][td], g['width'][td], dep[can], g['height'][td])
                    for i_, dd in zip(td[good], dep[can][good]):
                        tips[i_] = tips[i_] - (float(g['depth'][i_]) - float(dd)) * axes[i_, :, 0]
                        g['depth'][i_] = dd
                    ok_now[np.isin(cb, td[good])] = True
                    self.stats['made shallower'] = self.stats.get('made shallower', 0) + int(good.sum())
                hb = hand_body_hits(points, g['t'][cb], g['R'][cb], g['depth'][cb])
                free[cb[hb]] = False
                self.stats['hand body hit'] = self.stats.get('hand body hit', 0) + int(hb.sum())
            if getattr(self, 'cam_check', False) and free[c].any():
                # 10/12: the D405 + mount too: free if one of the two symmetric headings keeps it out of the cloud; the free one is
                # the one published (y and z of the grasp frame turned when only the other side is free)
                cc = c[free[c]]
                hit_a = camera_hits(points, g['t'][cc], g['R'][cc], g['depth'][cc], 1.0, self.camera_bounds)
                hit_b = camera_hits(points, g['t'][cc], g['R'][cc], g['depth'][cc], -1.0, self.camera_bounds)
                turn = hit_a & ~hit_b
                if turn.any():
                    g['R'][cc[turn]] = g['R'][cc[turn]] @ np.diag([1.0, -1.0, -1.0])
                    axes[cc[turn], :, 1] *= -1.0   # the base-frame axes the published pose is made of (y closing, z height)
                    axes[cc[turn], :, 2] *= -1.0
                # one side only free (either way): the brain must not turn the heading by 180 deg (GraspPose.gripper_camera False)
                self._cam_locked.update(int(i) for i in cc[hit_a ^ hit_b])
                free[cc[hit_a & hit_b]] = False
                self.stats['camera hit'] = self.stats.get('camera hit', 0) + int((hit_a & hit_b).sum())
            checked[c] = True

        order = np.where(ok)[0][np.argsort(-scores[ok])]
        for i in range(0, len(order), 64):
            check(order[i:i + 64])
            if free.any():
                break
        if free.any() and self.last is not None:
            keep = (ok & ~checked & (scores >= self.keep_ratio * scores[free].max())
                    & (np.linalg.norm(tips - self.last[0], axis=1) < 0.03)
                    & (axes[:, :, 0] @ self.last[1] > np.cos(np.radians(30.0))))
            if keep.any():
                check(np.where(keep)[0])
        return free

    def _tf_matrix(self, frame, stamp_msg):
        tf = self.tf.lookup_transform(self.base_frame, frame, Time.from_msg(stamp_msg)).transform
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]).as_matrix()
        T[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
        return T

    def _policy_step(self, rgb, depth, image_region, depth_msg, t):
        """GenH2R closed loop (15/11): the measured hand (fr3_hand, as HandoverSim's panda_hand) -> the policy's next hand target,
        published as the TCP pose (fr3_hand_tcp) of a GraspPose; score 1 = the policy's termination test passed (close now)."""
        try:
            T_we = self._tf_matrix('fr3_hand', depth_msg.header.stamp)
            T_wt = self._tf_matrix('fr3_hand_tcp', depth_msg.header.stamp)
        except TransformException:
            return
        self.backend.T_we = T_we
        r = self.backend(None, depth, self.K, image_region)
        if r is None:
            self.stats['no grasp'] += 1
            return
        tcp = r['target'] @ (np.linalg.inv(T_we) @ T_wt)
        out = GraspPose(width=0.08, score=1.0 if r['reached'] else 0.0, confidence=1.0, gripper_camera=True)
        out.header.frame_id, out.header.stamp, out.source_stamp = self.base_frame, depth_msg.header.stamp, depth_msg.header.stamp
        q = Rotation.from_matrix(tcp[:3, :3]).as_quat()
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, tcp[:3, 3])
        out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = map(float, q)
        out.valid_until.sec, out.valid_until.nanosec = divmod(int((t + 0.5) * 1e9), 1_000_000_000)
        self.pub.publish(out)

    def publish(self, depth_msg, pose, g, hand, hand_surface, points, region, skeleton, t_start, frame):
        R, t_cam = pose
        rot = g['R']  # graspnet: x approach, y closing
        _ts = time.monotonic()
        tips = (g['t'] + g['depth'][:, None] * rot[:, :, 0]) @ R.T + t_cam  # camera -> base
        axes = np.einsum('ij,njk->nik', R, rot)
        scores = g['score']

        ok = np.ones(len(scores), bool)
        why = self._why = np.zeros(len(scores), int)   # 23/12, for the log only: the first check (REFUSED_BY) that refused each candidate

        def mark(stage):
            why[(why == 0) & ~ok] = stage

        if skeleton is not None:  # whole gripper off the hand skeleton, the object between the fingers
            # 10/12/2026 (twin A/B, no feasibility: the Franka Hand closed on the person's fingers in GRIP, hammer 1055 N, screwdriver /
            # pen 31-64 N, clearance -0.6..1.1 cm though the TCP reached the grasp within 5 mm): the hand check with the fingers as they
            # come down, OPEN (hand_check_open_width_m, 0.08 = the Franka Hand open), not at the grasp's width (1-3 cm)
            ok = skeleton_clear(tips, axes, np.maximum(g['width'], self.check_open_w), *skeleton)
            mark(1)
            r21 = hand_frame_at(self, stamp(depth_msg))
            if self.d455_gap > 0.0 and r21 is not None and abs(r21[0] - stamp(depth_msg)) <= 0.15 and ok.any():
                sk = skeleton_of(r21[1])
                if sk is not None:
                    global HAND_GAP
                    g0 = HAND_GAP
                    HAND_GAP = self.d455_gap
                    try:
                        ix = np.flatnonzero(ok)
                        ok[ix] = skeleton_clear(tips[ix], axes[ix], np.maximum(g['width'][ix], self.check_open_w), *sk)
                    finally:
                        HAND_GAP = g0
                    self.stats['d455 skeleton'] = self.stats.get('d455 skeleton', 0) + 1
                    mark(2)
            if not ok.any():
                self.stats['near hand'] += 1
                return
            obj = points[region]
            obj = obj[::max(1, len(obj) // 3000)] @ R.T + t_cam  # 4/11 night: thinned before the bone distances
            obj = obj[seg_dist(obj, *skeleton).min(1) >= BONE_R + 0.005]  # region pixels on the fingers out
            obj = obj[::max(1, len(obj) // 1500)]
            idx = np.where(ok)[0]
            ok[idx] = (len(obj) > 0 and between_fingers(obj, g['t'][idx] @ R.T + t_cam, axes[idx], g['depth'][idx],
                                                        g['width'][idx])) | self._known_place(g)[idx]
            mark(3)
            if not ok.any():
                self.stats['off object'] += 1
                return
            sg = getattr(self, 'surface_gap', 0.0)
            if sg > 0.0 and len(hand_surface) and ok.any():
                # 10/12: the gripper (fingers open along their length, its body, the D405) >= surface_gap from the hand's surface
                from scipy.spatial import cKDTree
                # the object's edge pixels the mask missed are not hand: surface points within 1.5 cm of the object out
                objp = points[region][::max(1, int(region.sum()) // 1500)] @ R.T + t_cam if region.any() else np.zeros((0, 3))
                hs = hand_surface
                if len(objp):
                    hs = hs[cKDTree(objp).query(hs)[0] >= 0.015]
                if not len(hs):
                    hs = np.full((1, 3), 1e3)
                tree = cKDTree(hs)
                ix = np.flatnonzero(ok)
                x_, y_ = axes[ix, :, 0], axes[ix, :, 1]
                z_ = np.cross(x_, y_)
                wo = np.maximum(g['width'][ix], self.check_open_w)
                pts = [tips[ix] + sd * 0.5 * wo[:, None] * y_ - f * self.finger_out * x_ for sd in (-1.0, 1.0) for f in (0.0, 0.5, 1.0)]
                for bx in (-HAND_BOX_X[1], -HAND_BOX_X[0]):
                    for by in (HAND_BOX_Y[0], 0.0, HAND_BOX_Y[1]):
                        for bz in (HAND_BOX_Z[0], HAND_BOX_Z[1]):
                            pts.append(tips[ix] - bx * x_ + by * y_ + bz * z_)
                G = np.stack(pts, 1)
                dmin = tree.query(G.reshape(-1, 3))[0].reshape(len(ix), -1).min(1)
                bad = dmin < sg
                ok[ix[bad]] = False
                mark(4)
                self.stats['near hand surface'] = self.stats.get('near hand surface', 0) + int(bad.sum())
                if not ok.any():
                    self.stats['near hand'] += 1
                    return
        else:  # finger pads away from the landmarks and from the whole hand surface
            lm = np.array([[p.x, p.y, p.z] for p, s in zip(hand.positions, hand.landmark_state) if s in TRACKED]
                          if hand is not None else np.zeros((0, 3))).reshape(-1, 3)
            for side in (-1.0, 1.0):
                fingers = tips + side * 0.5 * np.maximum(g['width'], self.check_open_w)[:, None] * axes[:, :, 1]
                for pts, clearance in ((lm, self.clearance), (hand_surface, self.finger_clearance)):
                    if len(pts):
                        ok &= np.linalg.norm(fingers[:, None] - pts[None], axis=2).min(1) >= clearance
            if not ok.any():
                self.stats['near hand'] += 1
                return
        self.t_pub.setdefault('hand checks', []).append(1e3 * (time.monotonic() - _ts))
        t = stamp(depth_msg)
        palm = min(list(self.normals), key=lambda n: abs(n[0] - t), default=None)  # palm normal of that frame
        if palm is not None and abs(t - palm[0]) <= self.palm_max_age_s and self.palm_approach < np.pi:
            ps_ = palm_side_ok(axes[:, :, 0], palm[1], self.palm_approach, getattr(self, 'palm_top_deg', 0.0))
            lv_ = getattr(self, '_palm_side_level_ok', None)
            if lv_ is not None and time.monotonic() - lv_ < 2.0:
                # 20/12 (rules_flat_over_m): a flat object sticking out of the palm, taken level on that part: the approach lies in
                # the palm's plane (the lower finger where there is no hand), which the palm-side cone would refuse
                nn_ = palm[1] / max(np.linalg.norm(palm[1]), 1e-9)
                ps_ |= np.abs(axes[:, :, 0] @ nn_) < np.sin(np.radians(25.))
            ok &= ps_
            mark(5)
            if not ok.any():
                self.stats['palm side'] += 1
                return
        _tc = time.monotonic()
        ok = self._collision_free(points, g, ok, tips, axes)
        mark(6)
        self.t_pub.setdefault('collision', []).append(1e3 * (time.monotonic() - _tc))
        if not ok.any():
            self.stats['collision'] += 1
            return

        if self.closing_wrist_radius > 0.0:
            ix = np.flatnonzero(ok)
            tcp = tips[ix] - (1.0 - self.tcp_at_depth) * g['depth'][ix, None] * axes[ix, :, 0]
            ok[ix] = closing_clear(tcp, axes[ix], hand_frame_at(self, t), t, self.closing_wrist_radius, self.d455_gap)
            mark(7)
            self.stats['closing path'] = self.stats.get('closing path', 0) + int((~ok[ix]).sum())
            if not ok.any():
                return

        # 10/12/2026 v34 (v33's HAND FORCE log: the person's THUMB hit the Franka Hand's body (pb_f_thumb_2 - fr3_hand, 9x) and link 7
        # (pb_f_thumb_0 - fr3_link7, 6x), the gripper's fingers only 4x): the thumb's 4 D455 points (1-4) against the hand's body
        # box and link 7 (a 5 cm cylinder 13-25 cm back along the approach), thumb_gap_m of margin; kept only if a candidate survives
        tg = getattr(self, 'thumb_gap', 0.0)
        r21t = hand_frame_at(self, stamp(depth_msg))
        if tg > 0.0 and r21t is not None and abs(r21t[0] - stamp(depth_msg)) <= 0.3:
            th = r21t[1][1:5]
            th = th[np.isfinite(th).all(1)]
            ix = np.flatnonzero(ok)
            if len(th) and len(ix):
                x_, y_ = axes[ix, :, 0], axes[ix, :, 1]
                z_ = np.cross(x_, y_)
                hit = np.zeros(len(ix), bool)
                for P in th:
                    q = P[None] - tips[ix]
                    a, b, c = -(q * x_).sum(1), (q * y_).sum(1), (q * z_).sum(1)   # a: behind the tips along the approach
                    body = ((a > -HAND_BOX_X[1] - tg) & (a < -HAND_BOX_X[0] + tg) & (np.abs(b) < HAND_BOX_Y[1] + tg)
                            & (np.abs(c) < HAND_BOX_Z[1] + tg))
                    l7 = (a > 0.12) & (a < 0.26) & (np.hypot(b, c) < 0.05 + tg)
                    hit |= body | l7
                if (~hit).any():
                    ok[ix[hit]] = False
                    self.stats['thumb on the hand body'] = self.stats.get('thumb on the hand body', 0) + int(hit.sum())
        # 10/12/2026 v33 (the remaining hand contacts: fist-held screwdriver / pen / hammer closed 0-5 mm from the fingers though
        # every gap rule passed): ranking only (the published score stays the evaluator's), the gripper's open fingers within
        # hand_far_m of the D455 skeleton (the tracker's 21 points, the thumb included) rank lower, linearly
        hf = getattr(self, 'hand_far', 0.0)
        r21 = hand_frame_at(self, stamp(depth_msg))
        if hf > 0.0 and r21 is not None and abs(r21[0] - stamp(depth_msg)) <= 0.3:
            kp = r21[1][np.isfinite(r21[1]).all(1)]
            ix = np.flatnonzero(ok)
            if len(kp) and len(ix):
                wo = np.maximum(g['width'][ix], self.check_open_w)
                F = np.stack([tips[ix] + sd * 0.5 * wo[:, None] * axes[ix, :, 1] - f * self.finger_out * axes[ix, :, 0]
                              for sd in (-1.0, 1.0) for f in (0.0, 0.5, 1.0)], 1)
                dk = np.linalg.norm(F[:, :, None, :] - kp[None, None], axis=3).min((1, 2))
                scores = np.asarray(scores, float).copy()
                scores[ix] = scores[ix] * np.clip(dk / hf, 0.2, 1.0)
        # 10/12/2026 v33 (the can: 4/4 'no grasp', held 73-77 cm from the base, the TCP 6 cm short of a top grasp): ranking only,
        # the grasps whose wrist (21 cm back along the approach) is beyond the FR3's comfortable reach from the shoulder rank lower
        rw = getattr(self, 'reach_wrist', 0.0)
        if rw > 0.0:
            ix = np.flatnonzero(ok)
            wr = tips[ix] - 0.21 * axes[ix, :, 0] - np.array([0.0, 0.0, 0.333])
            dw = np.linalg.norm(wr, axis=1)
            scores = np.asarray(scores, float).copy()
            scores[ix] = scores[ix] * np.clip((rw + 0.08 - dw) / 0.08, 0.2, 1.0)
        # best score, but keep the previous grasp while it is still close and good enough
        idx = np.where(ok)[0]
        best = idx[np.argmax(scores[idx])]
        if self.last is not None:
            near = [i for i in idx if np.linalg.norm(tips[i] - self.last[0]) < 0.03
                    and axes[i, :, 0] @ self.last[1] > np.cos(np.radians(30.0))
                    and scores[i] >= self.keep_ratio * scores[best]]
            if near:
                best = max(near, key=lambda i: scores[i])
        self.last = (tips[best], axes[best, :, 0])
        same = [np.linalg.norm(tip - tips[best]) < 0.03 and a @ axes[best, :, 0] > np.cos(np.radians(30.0))
                for tip, a in self.recent]
        self.recent.append(self.last)

        x_ap, y_cl = axes[best, :, 0], axes[best, :, 1]
        R_tcp = np.column_stack([np.cross(y_cl, x_ap), y_cl, x_ap])  # Franka TCP: z approach

        # 10/12/2026: gripper_camera False = only this heading keeps the D405 clear of the cloud (camera_hits): not to be turned 180 deg
        cam_free_both = int(best) not in getattr(self, '_cam_locked', set())
        sc_pub = float(g['score_eval'][best]) if 'score_eval' in g and len(g['score_eval']) > best else float(scores[best])
        if 'own' in g and getattr(self, 'rules_true_score', False):   # 23/12: what the evaluator says of this grasp, not its place in the list
            sc_pub = float(g['own'][best])
        out = GraspPose(width=float(g['width'][best]), score=sc_pub, gripper_camera=cam_free_both)
        self.best_pick = (tips[best].copy(), int(g['idx'][best])) if 'idx' in g else None  # for handover_grasp_rl (extent)
        out.header.stamp, out.header.frame_id = depth_msg.header.stamp, self.base_frame
        out.source_stamp = depth_msg.header.stamp
        out.confidence = float(np.clip(scores[best], 0.0, 1.0) * (1 + sum(same)) / (1 + len(same)))
        out.valid_until.sec, out.valid_until.nanosec = divmod(int((t + self.validity_s) * 1e9), 1_000_000_000)
        # 15/11: tcp_at_depth = fraction of the net's depth the Franka TCP (pad centre, fr3_hand_tcp) goes past the grasp point t: 1 = the
        # finger tips of the graspnet format (as before), 0 = t itself, where the graspnet contact is (a 7 cm ball closed at 60 mm, 1.8 cm
        # past its equator, with 1: popped out). The checks above still use the tips (the fingers' reach).
        pos = tips[best] - (1.0 - self.tcp_at_depth) * float(g['depth'][best]) * axes[best, :, 0]
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, pos)
        qx, qy, qz, qw = Rotation.from_matrix(R_tcp).as_quat()
        out.pose.orientation.x, out.pose.orientation.y = float(qx), float(qy)
        out.pose.orientation.z, out.pose.orientation.w = float(qz), float(qw)

        # D405 view of this frame for track(); the grasp goes out moved to the newest D405 frame already (the cycle and
        # the checks took ~0.2 s), as the republished ones
        near = [(abs(tp - t), p) for tp, p in list(self.palms) if abs(tp - t) <= 0.1]
        grey, outline, depth = frame
        _tv = time.monotonic()
        if self.publish_first:
            with self.lock:
                newest = self.frames[-1] if self.frames else None
            if newest is None or stamp(newest[0]) <= t:  # nothing newer to move it to: out now, the view after
                self.pub.publish(out)
                now = self.get_clock().now().nanoseconds * 1e-9
                self.ages.append((t_start, now - t, now - stamp(out)))
                self.t_select.append(1e3 * (time.monotonic() - getattr(self, '_job_t', time.monotonic())))
                self.stats['published'] += 1
                self.last_published_frame = t
                corners = outline_corners(grey, outline)
                centre = outline_centre(outline, depth, *pose, self.K)
                self.shift = None
                self.view = (None if corners is None or centre is None else
                             dict(grey=grey, corners=corners, mask=outline, centre=centre, t=t))
                self.source = (out, min(near, key=lambda x: x[0])[1] if near else None)
                return best
        corners = outline_corners(grey, outline)
        centre = outline_centre(outline, depth, *pose, self.K)
        self.shift = None
        self.view = (None if corners is None or centre is None else
                     dict(grey=grey, corners=corners, mask=outline, centre=centre, t=t))
        self.source = (out, min(near, key=lambda x: x[0])[1] if near else None)
        with self.lock:
            newest = self.frames[-1] if self.frames else None
        if newest is not None and stamp(newest[0]) > t:
            self.track(*newest)
        shift = self.shift
        self.t_pub.setdefault('view+track', []).append(1e3 * (time.monotonic() - _tv))
        sent = out
        if shift is not None:
            sent = GraspPose(width=out.width, score=out.score, confidence=out.confidence, gripper_camera=out.gripper_camera,
                             source_stamp=out.source_stamp)
            sent.header.frame_id, sent.pose.orientation = out.header.frame_id, out.pose.orientation
            sent.header.stamp.sec, sent.header.stamp.nanosec = divmod(int(shift[0] * 1e9), 1_000_000_000)
            sent.valid_until.sec, sent.valid_until.nanosec = divmod(int((shift[0] + self.validity_s) * 1e9),
                                                                    1_000_000_000)
            moved = pos + shift[1]
            if not self._shift_clear(moved, sent.pose.orientation, shift[0]):
                return
            sent.pose.position.x, sent.pose.position.y, sent.pose.position.z = map(float, moved)
        self.pub.publish(sent)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.ages.append((t_start, now - t, now - stamp(sent)))
        self.t_select.append(1e3 * (time.monotonic() - getattr(self, '_job_t', time.monotonic())))
        self.stats['published'] += 1
        self.last_published_frame = t
        return best


# ============================================================ grasp executor
def main(args=None):
    rclpy.init(args=args)
    node = GraspPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
