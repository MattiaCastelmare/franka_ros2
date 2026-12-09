"""The distance messages built from DistanceEngine's control-point results.

MultiDistance: one entry per segment (its nearest control point), for the logs and views.
MultiLinkDistance (/cbf/per_link_distances): one entry per CONTROL POINT, read by the gesture's anti-collision.
LinkDistance.distance is the surface gap (capsule radius and mask dilation already subtracted, clamped at 0);
0.0 means at the surface and is a valid measurement."""
from __future__ import annotations

import math

from typing import Any

import numpy as np

from franka_thales_msgs.msg import (
    HumanRobotDistance, LinkDistance, MultiDistance, MultiLinkDistance)
from geometry_msgs.msg import Point, Vector3

from franka_thales_experiments.utils.distance_engine import ControlPointResult


def find_pt_confidence(best_result: float, n_pts: int) -> float:
    """Compute confidence score based on valid point count and distance value."""
    lm_conf = float(np.clip(n_pts / 500.0, 0.2, 1.0))
    dist_conf = (
        1.0 if best_result < 2.0
        else float(np.clip(1.0 - (best_result - 2.0) / 3.0, 0.3, 1.0))
    )
    return float(np.clip(lm_conf * dist_conf, 0.0, 1.0))

def get_safety_zone(distance: float, zones: dict) -> str:
    """Safety-zone label of a distance [m] from the zones thresholds (critical / danger / warning), else 'safe';
    'unknown' without zones."""
    if not zones:
        return 'unknown'
    if distance <= zones.get('critical', 0.1):
        return 'critical'
    if distance <= zones.get('danger', 0.2):
        return 'danger'
    if distance <= zones.get('warning', 0.3):
        return 'warning'
    return 'safe'

def build_cp_messages(
    cp_results: list,
    n_pts: int,
    stamp: Any,
    frame_id: str,
    segment_links: list,
    thresholds: dict,
    fallback: float,
    zones: dict,
    return_cluster_ids: bool = False,
) -> tuple:
    """(MultiDistance, MultiLinkDistance) from the control-point results, plus the cluster id of every link entry
    with return_cluster_ids. With multi_obstacle_k > 1 a control point gets one LinkDistance per obstacle: its
    nearest first, then the nearest point of each other cluster, adjacent."""
    min_thresh = thresholds['min_thresh']
    max_thresh = thresholds['max_thresh']

    # One pass: the best result per segment (MultiDistance) and every control point by link (MultiLinkDistance).
    seg_best: dict[int, ControlPointResult] = {}
    by_link:  dict[str, list] = {}
    for r in cp_results:
        s = r.seg_idx
        if s not in seg_best or r.distance < seg_best[s].distance:
            seg_best[s] = r
        by_link.setdefault(r.end_link, []).append(r)

    # ── MultiDistance (one HumanRobotDistance per segment) ────────────────
    entries = []
    for r in seg_best.values():
        msg = HumanRobotDistance()
        msg.header.stamp    = stamp
        msg.header.frame_id = frame_id
        msg.robot_link_name = r.end_link
        d  = r.distance
        di = r.direction
        if math.isfinite(d) and min_thresh <= d <= max_thresh and di is not None:
            pt = r.point
            msg.valid    = True
            msg.distance = d
            msg.closest_point_robot = Point(
                x=float(pt[0]), y=float(pt[1]), z=float(pt[2]))
            msg.direction = Vector3(
                x=float(di[0]), y=float(di[1]), z=float(di[2]))
            msg.zone       = get_safety_zone(d, zones)
            msg.confidence = float(find_pt_confidence(d, n_pts))
        else:
            msg.valid    = False
            msg.distance = fallback
        entries.append(msg)

    multi_msg = MultiDistance()
    multi_msg.header.stamp    = stamp
    multi_msg.header.frame_id = frame_id
    multi_msg.distances       = entries

    # Ordered by segment_links, then (seg_idx, cp_idx): a stable row order frame to frame. robot_link_name repeats
    # across the control points of a link; closest_point_robot tells them apart.
    link_entries = []
    link_cluster_ids = []
    for lk in segment_links:
        for r, d, di, obs, cid, rng in _cp_rows(by_link.get(lk, ())):
            pt  = r.point
            ld  = LinkDistance()
            ld.robot_link_name = lk
            if pt is not None:
                ld.closest_point_robot = Point(
                    x=float(pt[0]), y=float(pt[1]), z=float(pt[2]))
            if obs is not None:
                ld.closest_point_human = Point(
                    x=float(obs[0]), y=float(obs[1]), z=float(obs[2]))
            if di is not None:
                ld.direction = Vector3(
                    x=float(di[0]), y=float(di[1]), z=float(di[2]))
            # 0.0 is the wire default and the "not carried" sentinel — see
            # LinkDistance.range_m. A real range is never exactly 0.0, so
            # only publish when there is a finite, positive measurement.
            if rng is not None and math.isfinite(rng) and rng > 0.0:
                ld.range_m = float(rng)
            ld.distance   = d
            # d >= 0, not > 0: a control point at the capsule surface reads exactly 0.0, the most urgent value, not a dropout.
            ld.valid      = math.isfinite(d) and d >= 0.0 and di is not None
            # Confidence from the pixel count and range (find_pt_confidence). Below min_thresh (contact regime, where the arm
            # may read itself) a flat 0.5: kept, but marked.
            if math.isfinite(d) and d < min_thresh:
                ld.confidence = 0.5
            else:
                ld.confidence = float(find_pt_confidence(d, n_pts))
            ld.zone       = get_safety_zone(d, zones)
            link_entries.append(ld)
            link_cluster_ids.append(cid)

    mld_msg = MultiLinkDistance()
    mld_msg.header.stamp    = stamp
    mld_msg.header.frame_id = frame_id
    mld_msg.links           = link_entries

    if return_cluster_ids:
        return multi_msg, mld_msg, link_cluster_ids
    return multi_msg, mld_msg


def _cp_rows(results):
    """``(r, distance, direction, obstacle_point, cluster_id, range_m)`` per
    LinkDistance.

    Control points in ``(seg_idx, cp_idx)`` order — the contractual row order —
    each one's own result first (rank 0, what was always published), then its
    ``extras`` (rank >= 1, only with multi_obstacle_k > 1).
    """
    for r in sorted(results, key=lambda x: (x.seg_idx, x.cp_idx)):
        yield (r, r.distance, r.direction, r.closest_obstacle_point,
               getattr(r, 'cluster_id', -1), getattr(r, 'range_m', None))
        for h in getattr(r, 'extras', ()):
            yield (r, h.distance, h.direction, h.point, h.cluster_id,
                  getattr(h, 'range_m', None))


