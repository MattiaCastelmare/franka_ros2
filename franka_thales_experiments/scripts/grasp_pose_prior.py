#!/usr/bin/env python3
"""Grasp pose node of grasp_method:=improved (robot_handover.launch.py, hand_tracker.launch.py, parameters in
config/grasp_improved.yaml; scripts/handover_grasp.py stays the base method): the grasp pose node with a human-like preference among the
HGGD grasps that pass its checks. The node picks the best HGGD score; here every score is first weighted by

  palm    approach along -palm normal (palm up: from above, perpendicular to the hand)        sigma PALM_DEG
  turn    approach close to the present TCP approach axis (least re-orientation of the wrist) sigma TURN_DEG
  yaw     closing axis close to the present finger axis (mod 180 deg)                         sigma YAW_DEG
  com     grasp centre close to the centroid of the object points (bench 28/10: grasps far from the centre of
          mass turn the object and drop it; sim 29/10 table: HGGD scored the screwdriver shaft tip, 15 cm away)
                                                                                              sigma COM_M
  short   on an elongated object (principal axes of its points, ratio > ELONGATED) the fingers close across it,
          perpendicular to its long axis (taken by the short side)                              sigma SHORT_DEG

w = exp(-(a_palm/s1)^2 - (a_turn/s2)^2 - (a_yaw/s3)^2), floored at FLOOR: HGGD still says where the object can be
grasped, the weights only say how a person would take it.

Geometric candidates (analytic_grasps), added to every HGGD output before the node's checks, as the top-down /
principal-axis grasps of the tabletop literature (Dex-Net 2.0, GPD; the 6-DoF networks keep them through the same
collision and reachability filters): approach along -palm normal (palm up / object on a table: from above), pads at
the middle of the object along the approach (half its width, at most MID_MAX; HGGD puts them just under the visible
surface: sim 27 and 29/10 the ball closed on its cap 3 cm above its centre and slipped) but PAD_ABOVE over its lowest
point, centred on the centroid, fingers across the short axis; an object wider than the opening: on its edge (cup
rim), fingers across the edge. Same checks as the HGGD grasps (object between the fingers, hand, collisions). Why: sim 29/10 on the 5090 (round 1), the ball on an open
palm was 0/3: side and low grasps won on score, the executor rejected them (IK, joint limit) or turned the wrist
200-400 deg per trial, the controller reset on the jumping target.

  POSE_SCRIPT=.../handover_grasp_prior.py (exp.launch.py), run as 'handover_grasp_prior.py pose --ros-args ...'
"""

import os
import sys

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import TransformException

import grasp_pose_hggd as HG

PALM_DEG, TURN_DEG, YAW_DEG, COM_M, SHORT_DEG, ELONGATED, FLOOR = 30.0, 45.0, 60.0, 0.03, 30.0, 1.4, 0.02
# ELONGATED 1.4 (was 2.0): the 11 x 6 cm mouse (1.8) got no short-side preference and was approached closing along its 11 cm
# side (sim 31/10, your screenshot 20:22). TOO_WIDE: cost of a closing axis across which the object is wider than the opening
TOO_WIDE = 20.0
EDGE_FRAC = 0.9  # an enclosing grasp opens at least ~ the section (0.6 let a 3.2 cm pinch on the 6 cm mouse through, sim 31/10 20:46)
TILT_DEG = 30.0  # tilted copies of the enclosing geometric grasp
REJECT_M, REJECT_DEG = 0.04, 35.0
RIM_DEPTH, WIDE_PALM_DEG = 0.03, 90.0  # rim pinch: pads 3 cm down the wall (the executor closes within approach_tol_m 2 cm: at 1.5 cm the pads closed over the rim, 4 empty of 6, sim 31/10); palm sigma for objects wider than the gripper
RIM_DOWN_DEG = 30.0  # rim_top, object wider than the opening: sigma of the approach from above (replaces palm and turn)
RIM_WALL, RIM_OPEN = 0.004, 0.035  # rim pinch from above: centre on the wall (half its thickness in), opening
FINGER_REACH = 0.02  # between_fingers: only points within the opening + this (the fingers' volume) count
MID_MAX, PAD_ABOVE, MARGIN, RIM_IN = 0.025, 0.018, 0.02, 0.012  # geometric candidates (analytic_grasps); PAD_ABOVE 1.8 cm (was 1.2): the node keeps the whole gripper >= BONE_R + HAND_GAP = 2.5 cm from the hand bones, ~1.2 cm under the skin: pads 1.2 cm over the palm were always "near hand" (sim 31/10, objects on the palm 49-85 % near hand)
EXPOSED_M = 0.02  # the 'com' target: object points at least this far from the hand bones (finger pad + gap)
# object resting on an open palm facing up (palm normal within PALM_UP_DEG of vertical): the gripper may come closer to the
# hand, PALM_UP_GAP instead of the node's HAND_GAP, and the pads down to PAD_ABOVE_UP over the object's bottom. sim 31/10: with
# 2.5 cm from the bones (~1.3 cm over the skin) low objects on the palm were 'near hand' in 68-97 % of the cycles, or held by
# their top only and dropped (cube, box, mouse); your choice: a smaller margin for objects resting on the palm only
PALM_UP_DEG, PALM_UP_GAP, PAD_ABOVE_UP = 35.0, 0.015, 0.018
# (31/10 evening: 0.008 / 0.010 put the fingers on the palm, -0.3..+0.5 cm, the hand pushed the gripper at 95 N and the mouse
# dropped 3 of 3; the simulator's ideal grasp, 1.3 cm from the hand and tilted, took it: back to the node's 1.5 cm, the tilted
# enclosing candidates keep the gripper off the palm)
# the same without a D405 skeleton (MediaPipe misses the hand under the object): the node's landmark test wants the pads 5 cm
# from the landmarks and 3 cm from the hand surface, impossible for an object resting on the palm (sim 31/10, mouse: 100 %
# 'near hand', no skeleton): BONE_R + PALM_UP_GAP from the landmarks, PALM_UP_GAP from the surface
PALM_UP_LM, PALM_UP_SURFACE = 0.03, 0.015
PALM_UP_APPROACH_DEG = 20.0  # (40 let tilted grasps win on the mouse; straight down as from home, your indication 31/10)
FINGER_M = 0.07  # straight finger length from the MCP in the 4-point skeleton
SKIN_M = 0.012  # palm skin over the tracker's palm point
CLEAR_PREF = 0.03  # preferred fingertip distance from the hand surface (bones - BONE_R)
MIN_SIDE = 0.004  # free opening per side for an object almost as wide as the gripper


def robust_extent(x):
    """Extent of the points along each column, 5th to 95th percentile: min-max took a stray mask pixel (sim 31/10: the 6 x 11 cm
    mouse measured up to 23 cm across, called 'wider than the gripper' and pinched like a cup rim)."""
    lo, hi = np.percentile(x, [5, 95], axis=0)
    return hi - lo


def between_fingers_local(obj, centre, axes, depth, width):
    """handover_grasp.between_fingers on the points the fingers can touch: |closing coordinate| <= width / 2 + FINGER_REACH.
    The node's test counted every object point in the fingers' slab, the far wall of a cup 10 cm away too: every rim pinch was
    'wider than the opening' and 'off centre' (sim 31/10: the cup never pinched on its rim, closed on chords of 48-79 mm and
    dropped). Same thresholds otherwise."""
    ok = np.zeros(len(centre), bool)
    for i in range(len(centre)):
        q = (obj - centre[i]) @ axes[i]
        y = q[(q[:, 0] > depth[i] - HG.FINGER_L) & (q[:, 0] < depth[i]) & (np.abs(q[:, 2]) < HG.SLAB_Z), 1]
        y = y[np.abs(y) <= 0.5 * width[i] + FINGER_REACH]
        if not len(y):
            continue
        inside = np.abs(y) <= 0.5 * width[i]
        ok[i] = (inside.sum() >= HG.MIN_IN and 1.0 - inside.mean() <= HG.MAX_OUT
                 and abs(y.max() + y.min()) / max(width[i], 2e-3) <= HG.CENTRE)
    return ok


class PriorPoseNode(HG.GraspPoseNode):
    def __init__(self):
        super().__init__()
        self._pose = None
        # sigma of the 'yaw' term; large = the wrist may turn freely (an object at rest, not a hand-over)
        self.yaw_deg = float(self.declare_parameter('yaw_deg', YAW_DEG).value)
        # grasps the executor could not reach (/handover/grasp_rejected: IK, joint limit, manipulability): the candidates within
        # REJECT_M / REJECT_DEG of one are skipped for reject_s, the next best goes out
        self.reject_s = float(self.declare_parameter('reject_s', 4.0).value)
        self.rim_top = bool(self.declare_parameter('rim_top', False).value)
        self.skeleton_fallback = bool(self.declare_parameter('skeleton_fallback', True).value)
        # ablation (sim 31/10 - 1/11): rules of 31/10 that can be switched off by name, comma separated: palm_bottom, palm_straight,
        # enclose, clear_pref, from_above, backoff, palm_margin
        self.off = set(filter(None, str(self.declare_parameter('rules_off', '').value).split(',')))
        self._rejected = []   # (time, tip, approach axis)
        self.create_subscription(PoseStamped, '/handover/grasp_rejected', self._on_rejected, 10)
        if self.backend is not None:
            hggd = self.backend
            self.backend = lambda rgb, depth, K, region: self.analytic_grasps(hggd(rgb, depth, K, region), depth, K,
                                                                               region, rgb)
        self._skel = (None, None)  # (rgb frame, its hand skeleton): computed once, for the candidates and the node's checks

    def _on_rejected(self, msg):
        q, p = msg.pose.orientation, msg.pose.position
        z = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[:, 2]
        self._rejected.append((self.get_clock().now().nanoseconds * 1e-9, np.array([p.x, p.y, p.z]), z))

    def track(self, rgb_msg, depth_msg):
        if os.environ.get('POSE_NO_TRACK') == '1':  # test: grasps not moved by the D405 optical flow
            return
        super().track(rgb_msg, depth_msg)

    def d405_pose(self, stamp):
        self._pose = super().d405_pose(stamp)  # the D405 pose of the frame HGGD is about to run on
        self._stamp = stamp
        return self._pose

    def d405_skeleton(self, rgb, *args):
        """The node's D405 skeleton (MediaPipe on the D405 frame); when MediaPipe misses the hand (under the object, sim 31/10:
        the mouse on the palm, no skeleton in any cycle) the main camera tracker's 21 points of the newest frame. On the robot
        they sit ~5 cm off on the D405 (main camera calibration, 17/10): a fallback, not the first choice."""
        if self._skel[0] is not rgb:
            sk = super().d405_skeleton(rgb, *args)
            # only for an open palm facing up, where straight fingers are a fair model (31/10: on a fist or a pinch the real fingers
            # are curled round the object where the model has none, grasps touching them passed, screwdriver and pen dropped)
            if sk is None and self.skeleton_fallback and self.hands and self.normals and self.palm_up(self.normals[-1][1]):
                sk = self.palm_skeleton(self.hands[-1])
            self._skel = (rgb, sk)
        return self._skel[1]

    @staticmethod
    def palm_skeleton(m):
        """Approximate hand bones from the main camera tracker's 4 points (wrist 0, MCP 5 / 9 / 17, base frame): the palm (wrist to
        each MCP, MCP to MCP) and straight fingers FINGER_M long from each MCP away from the wrist, the ring finger between middle
        and little. The tracker gives 4 points, not 21 (31/10: the 21-point fallback never worked, 3 skeletons in 273 cycles, and the
        node fell back to its 5 cm landmark test, which no grasp of a 6 cm object on the palm passes)."""
        pts = {i: np.array([p.x, p.y, p.z]) for i, p, st in zip(m.landmark_ids, m.positions, m.landmark_state)
               if st in HG.TRACKED}
        if not all(i in pts for i in (0, 5, 9, 17)):
            return None
        w, i5, i9, i17 = pts[0], pts[5], pts[9], pts[17]
        i13 = 0.5 * (i9 + i17)
        A, B = [w, w, w, w, i5, i9, i13], [i5, i9, i13, i17, i9, i13, i17]
        for mcp in (i5, i9, i13, i17):
            d = mcp - w
            A.append(mcp)
            B.append(mcp + FINGER_M * d / max(np.linalg.norm(d), 1e-6))
        return np.array(A), np.array(B)

    @staticmethod
    def palm_up(normal):
        """An open palm facing up: normal within PALM_UP_DEG of vertical."""
        return normal is not None and normal[2] / max(np.linalg.norm(normal), 1e-9) > np.cos(np.radians(PALM_UP_DEG))

    @staticmethod
    def exposed_target(P, skeleton):
        """Where a person would take a held object from the giver: the part outside the giver's hand nearest the object
        centroid (screwdriver held by the handle: the handle just out of the fist, not the shaft tip, not inside the fist).
        sim 31/10: 'com' pulled every grasp to the centroid inside the fist, the screwdriver was 'near hand' in 72% of the
        HGGD cycles. The centroid itself without a skeleton or with too little exposed object."""
        c = P.mean(0)
        if skeleton is None:
            return c
        free = HG.seg_dist(P, *skeleton).min(1) >= HG.BONE_R + EXPOSED_M
        if free.sum() < 10:
            return c
        Pf = P[free]
        k = np.argmin(np.linalg.norm(Pf - c, axis=1))
        return Pf[np.linalg.norm(Pf - Pf[k], axis=1) < 0.02].mean(0)

    def analytic_grasps(self, g, depth, K, region, rgb=None):
        """HGGD grasps (camera frame, graspnet axes) + the geometric ones of the object region."""
        if self._pose is None:
            return g
        R, t_cam = self._pose
        fx, fy, cx, cy = K
        v, u = np.nonzero(region)
        z = depth[v, u]
        keep = z > 0.07
        if keep.sum() < 30:
            return g
        u, v, z = u[keep], v[keep], z[keep]
        P = np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z]) @ R.T + t_cam  # object points, base
        palm = self.normals[-1][1] if self.normals else np.array([0.0, 0.0, 1.0])
        a = -palm / np.linalg.norm(palm)  # approach
        c = P.mean(0)
        s = (P - c) @ a  # along the approach, from the centroid
        e1 = np.cross(a, [1.0, 0.0, 0.0] if abs(a[0]) < 0.9 else [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(a, e1)
        Q = np.column_stack([(P - c) @ e1, (P - c) @ e2])
        _, vec = np.linalg.eigh(np.cov(Q.T))
        minor = vec[0, 0] * e1 + vec[1, 0] * e2  # short axis in the plane across the approach
        major = np.cross(a, minor)
        lo, hi = np.percentile(P @ minor, [2, 98])
        width = hi - lo
        top = np.percentile(s, 3)  # nearest visible surface along the approach
        bottom = np.percentile(s, 97)  # lowest visible point (resting on the table / the palm)
        cands = []  # (tip, closing axis, opening)
        pad_above = PAD_ABOVE_UP if self.palm_up(palm) else PAD_ABOVE
        if self.palm_up(palm) and self.palms and 'palm_bottom' not in self.off:  # resting on the palm: its bottom is the palm skin, not the visible (top) points
            n = palm / np.linalg.norm(palm)
            bottom = float((self.palms[-1][1] + SKIN_M * n - c) @ a)
        # an object that fits with at least MIN_SIDE a side opens the gripper fully rather than going to the edge pinches: a 6 cm
        # mouse measured 6.1 cm + MARGIN went over the 8 cm opening and was pinched on a corner (40 mm), dropped (sim 31/10)
        if width + MARGIN <= self.max_width or width + 2 * MIN_SIDE <= self.max_width:
            d = min(top + min(0.5 * width, MID_MAX), bottom - pad_above)
            cands.append((c + d * a, minor, min(width + MARGIN, self.max_width)))
            # the same grasp tilted by +-TILT_DEG about the closing axis: the fingers enclose the same section, the gripper body
            # leans away from the hand (sim 31/10: the 6 cm mouse on the palm, its top-down enclosing grasps 'near hand', the
            # ideal grasp of the simulator, 35 deg off vertical, took it at once)
            for sgn in (() if self.palm_up(palm) and 'palm_straight' not in self.off else (-1.0, 1.0)):  # on an upturned palm: straight down only
                at = Rotation.from_rotvec(sgn * np.radians(TILT_DEG) * minor).apply(a)
                cands.append((c + d * a, minor, min(width + MARGIN, self.max_width), at))
            skel = self.d405_skeleton(rgb, depth, K, R, t_cam, region) if rgb is not None else None
            ct = self.exposed_target(P, skel)
            local = P[np.linalg.norm(P - ct, axis=1) < 0.03]
            if np.linalg.norm(ct - c) > 0.01 and len(local) >= 10:  # the same grasp on the exposed part
                sl = (local - ct) @ a
                wl = np.ptp(local @ minor)
                dl = min(np.percentile(sl, 3) + min(0.5 * wl, MID_MAX), np.percentile(sl, 97) - pad_above)
                cands.append((ct + dl * a, minor, min(wl, width) + MARGIN))
        else:  # wider than the opening: on its edge, fingers across the edge (radial)
            for axis in (minor, -minor, major, -major):
                r = np.percentile((P - c) @ axis, 98)
                near = (P - c) @ axis > r - 2 * RIM_IN
                if near.sum() < 10:
                    continue
                d = min(np.percentile(s[near], 3) + MID_MAX, bottom - PAD_ABOVE)
                cands.append((c + (r - RIM_IN) * axis + d * a, axis, 3 * RIM_IN + MARGIN))
            if self.rim_top:  # a cup is pinched on its wall from above, not from the side (sim 31/10: cup 0-2 of 4 in hand-overs)
                down = np.array([0.0, 0.0, -1.0])
                top_z = np.percentile(P[:, 2], 97)
                ch = c.copy()
                for k in range(8):
                    ang = np.pi * k / 4
                    radial = np.array([np.cos(ang), np.sin(ang), 0.0])
                    rr = np.percentile((P - c) @ radial, 98)
                    tip = ch + (rr - RIM_WALL) * radial
                    tip[2] = top_z - RIM_DEPTH
                    cands.append((tip, radial, RIM_OPEN, down))
        if not cands:
            return g
        depth0 = float(np.median(g['depth'])) if g is not None and len(g['score']) else 0.02
        height0 = float(np.median(g['height'])) if g is not None and len(g['score']) else 0.02
        score0 = float(np.max(g['score'])) if g is not None and len(g['score']) else 1.0
        rows = {k: [] for k in ('R', 't', 'width', 'depth', 'height', 'score')}
        for cand in cands:
            tip, y, w = cand[:3]
            ap = cand[3] if len(cand) > 3 else a
            x_c, y_c = R.T @ ap, R.T @ y
            rows['R'].append(np.column_stack([x_c, y_c, np.cross(x_c, y_c)]))
            rows['t'].append(R.T @ (tip - t_cam) - depth0 * x_c)
            rows['width'].append(min(w, self.max_width))
            rows['depth'].append(depth0)
            rows['height'].append(height0)
            rows['score'].append(score0)
        extra = {k: np.asarray(val, dtype=np.float32 if k != 'R' else np.float64) for k, val in rows.items()}
        if g is None or not len(g['score']):
            return extra
        return {k: np.concatenate([np.asarray(g[k]), extra[k].astype(np.asarray(g[k]).dtype)]) for k in extra}

    def tcp_axes(self, stamp):
        """(approach z, finger y) of the TCP in the base frame at stamp, None without TF."""
        try:
            tf = self.tf.lookup_transform(self.base_frame, self.link, Time.from_msg(stamp)).transform
        except TransformException:
            return None
        q = tf.rotation
        R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        if self.link.endswith('link8'):  # the hand is turned -45 deg about z on link 8
            return R[:, 2], R @ np.array([np.sin(np.pi / 4), np.cos(np.pi / 4), 0.0])
        return R[:, 2], R[:, 1]

    def publish(self, depth_msg, pose, g, *rest):
        R, t_cam = pose
        axes = np.einsum('ij,njk->nik', R, g['R'])  # graspnet: x approach, y closing; base frame
        points, region = rest[2], rest[3]
        t = HG.stamp(depth_msg)
        cost = np.zeros(len(g['score']))
        keep_only = None
        tips_all = (g['t'] + g['depth'][:, None] * g['R'][:, :, 0]) @ R.T + t_cam
        palm = min(list(self.normals), key=lambda n: abs(n[0] - t), default=None)
        wide = False
        if self.rim_top and region.sum() >= 30:  # wider than the gripper: the rim from above must not be ruled out by the palm term
            obj = points[region] @ R.T + t_cam
            xy = obj[:, :2] - obj[:, :2].mean(0)
            wide = robust_extent(xy @ np.linalg.eigh(np.cov(xy.T))[1][:, 0]) > self.max_width  # short horizontal side > the gripper
        if wide:
            # an object the fingers cannot enclose is pinched on its rim from above: its centre of mass lies along the closing axis,
            # gravity does not turn it between the pads (sim 31/10: the cup closed on a chord of its side wall, 38-50 mm, dropped
            # 4 of 5; the turn term ranked the top rim last because the arm came from the side)
            cost += (np.arccos(np.clip(axes[:, :, 0] @ np.array([0.0, 0.0, -1.0]), -1.0, 1.0)) / np.radians(RIM_DOWN_DEG)) ** 2
        elif palm is not None and abs(t - palm[0]) <= self.palm_max_age_s:
            a = np.arccos(np.clip(axes[:, :, 0] @ -palm[1], -1.0, 1.0))
            cost += (a / np.radians(PALM_DEG)) ** 2
        tcp = self.tcp_axes(depth_msg.header.stamp)
        if tcp is not None:
            z, y = tcp
            if not wide:
                cost += (np.arccos(np.clip(axes[:, :, 0] @ z, -1.0, 1.0)) / np.radians(TURN_DEG)) ** 2
            cost += (np.arccos(np.clip(np.abs(axes[:, :, 1] @ y), 0.0, 1.0)) / np.radians(self.yaw_deg)) ** 2
        if region.sum() >= 30:  # object centroid, on its part out of the hand (camera -> base) vs grasp centre (pads)
            obj = points[region] @ R.T + t_cam
            centroid = obj.mean(0)
            target = self.exposed_target(obj, rest[4])
            tips = (g['t'] + g['depth'][:, None] * g['R'][:, :, 0]) @ R.T + t_cam
            cost += (np.linalg.norm(tips - target, axis=1) / COM_M) ** 2
            # the closing axis must cross the object where it fits in the opening (any object, not only elongated ones)
            sub = obj[::max(1, len(obj) // 400)]
            across = robust_extent(sub @ axes[:, :, 1].T)
            # never below the object's smallest size seen whole by the main camera (/handover/hand_object dimensions): a partial
            # D405 view (300-1500 points, sim 31/10) measured the 6 x 11 x 3.5 cm mouse 4 cm across and let 2.3 cm pinches through
            o = getattr(self, 'obj', None)
            if o is not None and o.object_present:
                dims = np.array([o.dimensions.x, o.dimensions.y, o.dimensions.z])
                if np.all(np.isfinite(dims)) and dims.min() > 0.0:
                    across = np.maximum(across, dims.min())
                    # resting on an upturned palm: a horizontal closing axis spans at least the smaller horizontal size, the middle
                    # one of the three (the smallest is the height): sim 31/10, the 3.5 cm floor let 1.9-3.8 cm pinches of the 6 cm
                    # mouse side through
                    pn = min(list(self.normals), key=lambda q: abs(q[0] - t), default=None)
                    if pn is not None and self.palm_up(pn[1]):
                        horiz = np.abs(axes[:, :, 1] @ (pn[1] / np.linalg.norm(pn[1]))) < 0.5
                        across = np.where(horiz, np.maximum(across, np.sort(dims)[1]), across)
            cost += TOO_WIDE * (across > self.max_width) * (not wide)  # a wider-than-the-gripper object is pinched on its rim
            # an object that fits is enclosed, not pinched on an edge: opening < EDGE_FRAC of its section across the closing axis
            # (sim 31/10: the 6 cm mouse closed at 11-31 mm on an edge, dropped or not reached)
            cost += TOO_WIDE * ((g['width'] < EDGE_FRAC * across) & (across <= self.max_width)) * (not wide)
            # hard rule, not a cost (a cost is floored at FLOOR and the edge / long-side grasps still won when nothing else was
            # left, sim 31/10, your screenshot 20:44): an object with a side that fits is taken only across that side, enclosed;
            # with none of those passing the node's checks the robot waits for the next cycle
            enclose = (across <= self.max_width) & (g['width'] >= EDGE_FRAC * across)
            if not wide and enclose.any() and 'enclose' not in self.off:
                keep_only = enclose
            self.get_logger().info(f'section across the closing axis [cm] min {100 * across.min():.1f} max {100 * across.max():.1f}, '
                                   f'enclosing {int(enclose.sum())}/{len(across)}, wide {wide}, object points {len(obj)}',
                                   throttle_duration_sec=1.0)
            ev, vec = np.linalg.eigh(np.cov((obj - centroid).T))
            if ev[-1] > ELONGATED ** 2 * max(ev[-2], 1e-9):  # std ratio > ELONGATED: long axis vec[:, -1]
                off = np.arcsin(np.clip(np.abs(axes[:, :, 1] @ vec[:, -1]), 0.0, 1.0))  # 0: across the long axis
                cost += (off / np.radians(SHORT_DEG)) ** 2
        now = self.get_clock().now().nanoseconds * 1e-9
        self._rejected = [r for r in self._rejected if now - r[0] <= self.reject_s]
        if self._rejected:
            tips = (g['t'] + g['depth'][:, None] * g['R'][:, :, 0]) @ R.T + t_cam
            skip = np.zeros(len(cost), bool)
            for _, tip, z in self._rejected:
                skip |= (np.linalg.norm(tips - tip, axis=1) < REJECT_M) & (axes[:, :, 0] @ z > np.cos(np.radians(REJECT_DEG)))
            if not skip.all():
                cost = cost + 20.0 * skip   # exp(-20) is below FLOOR: ranked last, only if nothing else is left
        # fingertips away from the giver's hand: among the grasps the node will keep, prefer those whose fingertips stay farther
        # than CLEAR_PREF from the hand bones (sim 31/10: the mouse enclosed from above with the fingers on the palm, 111 N between
        # them and the hand, dropped; the simulator's ideal grasp, 1.3 cm from the hand, held)
        if rest[4] is not None and len(cost) and 'clear_pref' not in self.off:
            ftips = np.concatenate([tips_all + side * 0.5 * g['width'][:, None] * axes[:, :, 1] for side in (-1.0, 1.0)])
            clear = HG.seg_dist(ftips, *rest[4]).min(1).reshape(2, -1).min(0) - HG.BONE_R
            cost += (np.maximum(0.0, CLEAR_PREF - clear) / 0.01) ** 2
        g = dict(g, score=g['score'] * np.maximum(np.exp(-cost), FLOOR))
        # an object resting on an open palm facing up is taken from above: approach within PALM_UP_APPROACH_DEG of -palm normal,
        # a hard rule (sim 31/10 21:08: approaches 28-45 deg over the horizontal went between the giver's fingers or over the
        # mouse, closed on nothing or knocked it off; the one from above took it)
        if palm is not None and abs(t - palm[0]) <= self.palm_max_age_s and self.palm_up(palm[1]) and not wide:
            from_above = axes[:, :, 0] @ -palm[1] > np.cos(np.radians(PALM_UP_APPROACH_DEG))
            if 'from_above' not in self.off:
                keep_only = from_above if keep_only is None else keep_only & from_above
            # every grasp (HGGD's too) backed off along its approach until its pads are PAD_ABOVE over the object's bottom on the
            # palm: HGGD put some pad centres at the bottom, the executor pushed them into the palm (sim 31/10: up to 329 N)
            pp = min(list(self.palms), key=lambda q: abs(q[0] - t), default=None)
            if pp is not None and abs(pp[0] - t) <= 0.3 and 'backoff' not in self.off:
                n = palm[1] / np.linalg.norm(palm[1])
                # the object's bottom is the palm's skin (the palm point of the tracker + SKIN_M along the normal): seen from above
                # the D405 points are the object's top face, and the bottom taken from them put the pads over the mouse (31/10)
                bottom = float(pp[1] @ n) + SKIN_M
                height = tips_all @ n - bottom
                cosang = np.maximum(axes[:, :, 0] @ -n, 0.3)
                back = np.maximum(0.0, PAD_ABOVE - height) / cosang
                g = dict(g, t=np.asarray(g['t']) - back[:, None].astype(np.asarray(g['t']).dtype) * np.asarray(g['R'])[:, :, 0])
        if keep_only is not None:
            n = len(keep_only)
            g = {k: (np.asarray(v)[keep_only] if np.ndim(v) and len(v) == n else v) for k, v in g.items()}
        gap, clear = HG.HAND_GAP, (self.clearance, self.finger_clearance)
        up = (palm is not None and abs(t - palm[0]) <= self.palm_max_age_s and self.palm_up(palm[1])
              and 'palm_margin' not in self.off)
        if up:
            HG.HAND_GAP = PALM_UP_GAP  # read by skeleton_clear inside the node's publish
            self.clearance, self.finger_clearance = PALM_UP_LM, PALM_UP_SURFACE  # the landmark test (no skeleton)
        self.get_logger().info(f'palm {"none" if palm is None else np.round(palm[1], 2).tolist()} age '
                               f'{"-" if palm is None else round(t - palm[0], 2)} s, palm up {up}, skeleton {rest[4] is not None}',
                               throttle_duration_sec=2.0)
        try:
            return super().publish(depth_msg, pose, g, *rest)
        finally:
            HG.HAND_GAP = gap
            self.clearance, self.finger_clearance = clear


def main(args=None):
    if len(sys.argv) < 2 or sys.argv[1] != 'pose':
        HG.main(args)  # the executor role is the node's own
        return
    rclpy.init(args=args)
    if os.environ.get('POSE_LOCAL_BETWEEN', '1') == '1':
        HG.between_fingers = between_fingers_local
    node = PriorPoseNode()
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
