#!/usr/bin/env python3
"""Grasp pose node for the passive snap gripper of the LBR iisy (hardware/gripper on branch 3d-accessories, armed at 40 deg).

The gripper has no motor: the object pushes the central pad ~7 mm towards the flange, the latch lets go and the bands close
the claws. So a "grasp" is a push: where the pad touches the object and from where the gripper comes. The handover simulation
of the gripper (hardware/gripper/passive_gripper_handover.py: open flat compliant hand, objects 45-80 mm, aim error up to
10 mm, gripper turned up to 30 deg about its axis) held 334/336 hand-overs with the claws along the hand's fingers; across
the fingers the claws closed on the palm edges (handover study of 3/11/2026). Hence a geometric choice, no learning needed:

  object   the D405 points of the object (outline of the hand-object network, as grasp_method rl / improved)
  checks   palm up (normal within palm_up_deg of the vertical), object top >= min_top_m over the palm skin (the claw tips
           reach ~3 cm past the pad: lower objects bring them onto the hand), object width in [min_width_m, max_width_m]
  grasp    pad on the centre of the object's top (the points within top_band_m of its highest point over the palm),
           approach along -palm normal, the claws' opening axis (tool x) along the hand's fingers (wrist -> middle MCP
           of the tracker, in the palm plane)

Published as the other grasp nodes (/handover/grasp_pose, TCP = pad face, z approach); the executor (handover_grasp.py with
gripper_mode:=passive) pushes push_m past it, waits, and goes back up without any gripper command.
  run   handover_grasp_passive.py pose --ros-args -p ...
"""

import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

import handover_grasp as HG


class PassivePoseNode(HG.GraspPoseNode):
    def __init__(self):
        super().__init__()
        par = lambda n, v: self.declare_parameter(n, v).value
        self.palm_up_cos = np.cos(np.radians(float(par('palm_up_deg', 35.0))))
        self.min_top = float(par('min_top_m', 0.045))
        self.min_w, self.max_w = float(par('min_width_m', 0.035)), float(par('max_width_m', 0.085))
        self.top_band = float(par('top_band_m', 0.01))
        self.skin = float(par('palm_skin_m', 0.012))  # palm skin over the tracker's palm point
        self.skin_search = float(par('skin_search_m', 0.06))  # D405 skin height accepted within this of the tracker's
        self._pose_now = None
        self.backend = self.push_grasp
        self.passive_stats = {'not palm up': 0, 'too low': 0, 'size': 0, 'no hand': 0}
        self.get_logger().info('grasp backend: passive snap gripper (push on the top of the object, claws along the fingers)')

    def d405_pose(self, stamp):
        self._pose_now = super().d405_pose(stamp)
        return self._pose_now

    def _hand_frame(self):
        """(palm skin point, unit normal up, finger direction in the palm plane) from the newest tracker data, or None."""
        if not self.palms or not self.normals or not self.hands:
            return None
        palm, n = self.palms[-1][1], self.normals[-1][1]
        n = n / max(np.linalg.norm(n), 1e-9)
        if n[2] < 0:
            n = -n
        hand = self.hands[-1]
        pts = {int(i): np.array([p.x, p.y, p.z]) for i, p in zip(hand.landmark_ids, hand.positions)}
        if 0 not in pts or 9 not in pts:
            return None
        d = pts[9] - pts[0]
        d = d - (d @ n) * n
        if np.linalg.norm(d) < 1e-3:
            return None
        return palm + self.skin * n, n, d / np.linalg.norm(d)

    def push_grasp(self, rgb, depth, K, region):
        self.get_logger().info(f'passive: rejected so far {self.passive_stats}', throttle_duration_sec=5.0)
        if self._pose_now is None:
            self.passive_stats['no pose'] = self.passive_stats.get('no pose', 0) + 1
            return None
        R, t_cam = self._pose_now
        fx, fy, cx, cy = K
        v, u = np.nonzero(region)
        z = depth[v, u]
        ok = z > 0.07
        if ok.sum() < 30:
            self.passive_stats['few points'] = self.passive_stats.get('few points', 0) + 1
            return None
        v, u, z = v[ok], u[ok], z[ok]
        P = np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z]) @ R.T + t_cam  # base
        frame = self._hand_frame()
        if frame is None:
            self.passive_stats['no hand'] += 1
            return None
        skin, n, d = frame
        if n[2] < self.palm_up_cos:
            self.passive_stats['not palm up'] += 1
            return None
        # the palm skin from the D405 itself (5/11, lab bag: 'too low' on a 7 cm ball with the D455 palm, the two cameras
        # disagree by a few cm): the hand pixels in a ring around the object, their height along the tracker's normal
        r8 = region.astype(np.uint8)
        ring = (cv2.dilate(r8, np.ones((41, 41), np.uint8)) > 0) & ~(cv2.dilate(r8, np.ones((9, 9), np.uint8)) > 0)
        vr, ur = np.nonzero(ring[::2, ::2])
        vr, ur = 2 * vr, 2 * ur
        zr = depth[vr, ur]
        okr = (zr > 0.07) & (np.abs(zr - np.median(z)) < 0.10)
        if okr.sum() >= 50:
            Pr = np.column_stack([(ur[okr] - cx) * zr[okr] / fx, (vr[okr] - cy) * zr[okr] / fy, zr[okr]]) @ R.T + t_cam
            hr = (Pr - skin) @ n
            lo = np.percentile(hr, 10)  # the palm under the object, not the fingers curled around it
            if abs(lo) < self.skin_search:
                skin = skin + lo * n
                self.passive_stats['D405 skin'] = self.passive_stats.get('D405 skin', 0) + 1
        h = (P - skin) @ n
        top = np.percentile(h, 95)
        if top < self.min_top:
            self.passive_stats['too low'] += 1
            self.get_logger().info(f'passive: too low, top {100 * top:.1f} cm over the skin, object depth span '
                                   f'{100 * np.ptp(np.percentile(z, [2, 98])):.1f} cm, normal {np.round(n, 2).tolist()}',
                                   throttle_duration_sec=1.0)
            return None
        side = np.cross(n, d)
        w = max(np.ptp(P @ d), np.ptp(P @ side))
        claw_width = np.percentile(P @ d, 98) - np.percentile(P @ d, 2)
        side_width = np.percentile(P @ side, 98) - np.percentile(P @ side, 2)
        # The claw axis is fixed along d: a narrow transverse side cannot make an
        # oversized object fit. Stay within the footprint covered by the gripper study.
        if not (self.min_w <= claw_width <= self.max_w and self.min_w <= side_width <= self.max_w):
            self.passive_stats['size'] += 1
            return None
        band = P[h > top - self.top_band]
        c = band.mean(0)
        c = c - ((c - skin) @ n - top) * n  # on the top
        approach = -n
        # graspnet format in the camera frame: x approach, y "closing" = approach x claws axis (tool x along the fingers,
        # see handover_grasp.publish: R_tcp = [y x x, y, x])
        x_c = R.T @ approach
        y_c = R.T @ np.cross(approach, d)
        rot = np.column_stack([x_c, y_c, np.cross(x_c, y_c)])
        self.get_logger().info(f'passive grasp: top {100 * top:.1f} cm over the palm, object {100 * w:.1f} cm; '
                               f'rejected so far {self.passive_stats}', throttle_duration_sec=2.0)
        return {'R': rot[None], 't': (R.T @ (c - t_cam))[None], 'width': np.array([0.07]), 'depth': np.array([0.0]),
                'height': np.array([0.02]), 'score': np.array([1.0])}

    def publish(self, depth_msg, pose, g, hand, hand_surface, points, region, skeleton, t_start, frame):
        # the checks of the parallel gripper (fingers off the skeleton, object between the fingers, gripper volume) do not
        # apply: the claws are open around the object and close under it; the hand checks are in push_grasp
        super().publish(depth_msg, pose, g, None, np.zeros((0, 3)), points, region, None, t_start, frame)

    def _collision_free(self, points, g, ok, tips, axes):
        return ok


def main(args=None):
    if len(sys.argv) < 2 or sys.argv[1] != 'pose':
        HG.main(args)
        return
    rclpy.init(args=args)
    node = PassivePoseNode()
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
