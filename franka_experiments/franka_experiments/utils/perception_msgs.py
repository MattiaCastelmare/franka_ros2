"""Construction and interpretation of the distance messages (the publishing stays with the callers):

* :func:`build_cp_messages`: (MultiDistance, MultiLinkDistance) pair from DistanceEngine results
* :func:`labelled_links`: the per-control-point labels the CBF keys its rows on
* :func:`get_safety_zone`: distance → zone label
* :func:`find_pt_confidence`: distance + pixel count → confidence

``MultiDistance`` (legacy: visualiser, logger) has one entry per SEGMENT (argmin over its control points);
``MultiLinkDistance``, read by the CBF, one per CONTROL POINT, so ``robot_link_name`` repeats within a link and the
filter builds one row each. ``LinkDistance.distance`` is the surface gap (radius and dilation margin subtracted,
clamped at 0); exactly 0.0 is a valid measurement.
"""
from __future__ import annotations

import math
import time

from typing import Any

import numpy as np

from franka_msgs.msg import (
    HumanRobotDistance, LinkDistance, MultiDistance, MultiLinkDistance)
from geometry_msgs.msg import Point, Vector3

from franka_experiments.utils.distance_engine import ControlPointResult


def find_pt_confidence(best_result: float, n_pts: int) -> float:
    """Compute confidence score based on valid point count and distance value."""
    lm_conf = float(np.clip(n_pts / 500.0, 0.2, 1.0))
    dist_conf = (
        1.0 if best_result < 2.0
        else float(np.clip(1.0 - (best_result - 2.0) / 3.0, 0.3, 1.0))
    )
    return float(np.clip(lm_conf * dist_conf, 0.0, 1.0))

def get_safety_zone(distance: float, zones: dict) -> str:
    """Return the safety-zone label for *distance* given a zones config dict.

    Parameters
    ----------
    distance:
        Distance to the nearest obstacle in metres.
    zones:
        Dict with optional keys ``'critical'``, ``'danger'``, ``'warning'``
        (all thresholds in metres).  An empty or None dict returns ``'unknown'``.

    Returns
    -------
    str
        One of ``'critical'``, ``'danger'``, ``'warning'``, ``'safe'``,
        or ``'unknown'``.
    """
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
    """Build a (MultiDistance, MultiLinkDistance) pair from CP distance results.

    Parameters
    ----------
    cp_results:
        List of :class:`ControlPointResult` produced by ``DistanceEngine.compute``.
    n_pts:
        Number of valid depth points used during the computation (for confidence).
    stamp:
        ROS timestamp to attach to all message headers.
    frame_id:
        Robot base frame id (e.g. ``'fr3_link0'``).
    segment_links:
        Ordered list of link names for the ``MultiLinkDistance`` message;
        read from ``robot_cfg['segment_links']``.
    thresholds:
        Dict with keys ``'min_thresh'`` and ``'max_thresh'`` (metres).
    fallback:
        Distance value used for invalid / out-of-range entries.
    zones:
        Safety-zone thresholds dict (forwarded to :func:`get_safety_zone`).
    return_cluster_ids:
        Also return the cluster id of every ``MultiLinkDistance`` entry
        (index-aligned with ``links``, -1 = unknown), for
        :func:`annotate_track_fields`.

    Returns
    -------
    (MultiDistance, MultiLinkDistance)
        Both messages are fully populated and ready to publish.
        ``(MultiDistance, MultiLinkDistance, cluster_ids)`` with
        ``return_cluster_ids``.

    With ``perception.multi_obstacle_k > 1`` a control point carries up to k
    obstacle entries (``ControlPointResult.extras``) and gets one LinkDistance
    PER ENTRY: its own nearest point first, exactly as with k = 1, then the
    nearest point of each other cluster, right behind it with the same
    ``closest_point_robot``. :func:`labelled_links` reads the rank back from
    that adjacency.
    """
    min_thresh = thresholds['min_thresh']
    max_thresh = thresholds['max_thresh']

    # Single pass: best result per segment index (MultiDistance) and every control point grouped by end-link
    # (MultiLinkDistance; pooled to one per link, a second CP on the same link could close on the obstacle unseen).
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

    # MultiLinkDistance, one LinkDistance per CONTROL POINT, ordered by segment_links then (seg_idx, cp_idx): the row
    # order the CBF sees is stable frame to frame (OSQP warm starts depend on it). The repeated robot_link_name only
    # resolves a frame id; each CP's Jacobian is built at its own closest_point_robot.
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
            # d >= 0.0, not > 0.0: a control point at the capsule surface reports exactly 0.0 (clamped upstream, reachable
            # well before contact), the most urgent measurement of all. Only a non-finite distance or no direction is invalid.
            ld.valid      = math.isfinite(d) and d >= 0.0 and di is not None
            # Confidence from pixel count and range (find_pt_confidence), so the filter's min_confidence gate means
            # something. In the CONTACT REGIME (below min_thresh), where self-detection lives, a flat 0.5: above
            # min_confidence so the row survives, below any clean measurement so it is visibly marked.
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


def labelled_links(msg):
    """Yield ``(label, ld)`` for every entry of a MultiLinkDistance, valid or not.

    ``label`` is ``'<robot_link_name>#<k>'``, k counting the CONTROL POINTS of this link, advanced for EVERY entry
    (invalid ones included). The convention is a contract between three places: this module writes the track fields
    of the entry a ``skip_keys`` label names, ``cbf_safety_filter`` keys every per-control-point filter on it, and
    CBFDIAG prints it. Counting only the kept entries (as the consumer once did) shifted every later label when one
    was dropped, handing filters another control point's state. ``msg.links`` order is contractual (see
    ``build_cp_messages``), so the position is a stable identity.

    An entry with the same link and ``closest_point_robot`` as the previous one but a different
    ``closest_point_human`` is another obstacle of the same control point: ``'<link>#<k>.<rank>'`` (rank >= 1), k not
    advanced.
    """
    seen: dict = {}
    prev = None          # (robot key, human point) of the previous entry
    cp, rank = '', 0
    for ld in msg.links:
        pr, ph = ld.closest_point_robot, ld.closest_point_human
        robot = (ld.robot_link_name, pr.x, pr.y, pr.z)
        human = (ph.x, ph.y, ph.z)
        if prev is not None and robot == prev[0] and human != prev[1]:
            rank += 1
            prev = (robot, human)
            yield f'{cp}.{rank}', ld
            continue
        k = seen.get(ld.robot_link_name, 0)
        seen[ld.robot_link_name] = k + 1
        cp, rank, prev = f'{ld.robot_link_name}#{k}', 0, (robot, human)
        yield cp, ld


def annotate_track_fields(msg, pipeline, skip_keys=None, cluster_ids=None) -> int:
    """Fill the track fields of every entry of ``msg`` IN PLACE.

    Kept as a free function, and taking only the message and the pipeline, so
    the annotation rule is unit-testable without a node, a camera or a clock.

    Args:
        msg: the ``MultiLinkDistance`` about to be published.
        pipeline: an ``ObstacleTrackPipeline`` that has seen this frame.
        skip_keys: control-point labels (``'fr3_link5#0'``, same ``link#k``
            convention the CBF uses) whose track fields must be left at the
            all-zero "no track" defaults. This is where
            :class:`~franka_experiments.utils.self_detection.SelfDetectionMonitor`
            takes effect: a control point whose "obstacle" is moving rigidly
            with the arm gets no VELOCITY, while its DISTANCE goes out
            untouched. Suppressing an estimate degrades to today's behaviour;
            suppressing a distance would delete a barrier.
        cluster_ids: optional list index-aligned with ``msg.links``
            (``build_cp_messages(..., return_cluster_ids=True)``). An entry
            >= 0 gets the track of ITS OWN cluster
            (``pipeline.track_info_for_cluster``) rather than of whichever
            cluster sphere covers its point — with several rows per control
            point the nearest sphere is often another obstacle's. ``None``
            (always with multi_obstacle_k = 1) keeps the point lookup.

    Returns:
        How many entries were matched to a confirmed track.
    """
    skip = set(skip_keys or ())
    n = 0
    for i, (lbl, ld) in enumerate(labelled_links(msg)):
        # link#k positionally — the same label cbf_safety_filter builds, from
        # the same function, so a key means the same control point on both
        # sides of the wire.
        if lbl in skip:
            continue
        if not ld.valid:
            # An invalid entry has no meaningful closest_point_human — annotating
            # it would attach a velocity to a point that was never measured.
            continue
        p_base = np.array([ld.closest_point_human.x,
                           ld.closest_point_human.y,
                           ld.closest_point_human.z])
        cid = cluster_ids[i] if cluster_ids is not None else -1
        if cid == -2:
            # A PREDICTED impact point (utils.ballistic_prediction): a place,
            # not an obstacle. It must stay static — a track's velocity on it
            # would count the motion twice.
            continue
        if cid >= 0 and hasattr(pipeline, 'track_info_for_cluster'):
            info = pipeline.track_info_for_cluster(cid)
        elif hasattr(pipeline, 'track_info_for_point'):
            info = pipeline.track_info_for_point(p_base)
        else:
            # A pipeline (or a test double) that predates the latency fields:
            # velocity only, the rest stays at the "no estimate" defaults.
            from franka_experiments.utils.obstacle_track_pipeline import TrackInfo
            tid_, seen_, v_, P_ = pipeline.velocity_for_point(p_base)
            info = TrackInfo(tid_, seen_, np.asarray(v_), np.asarray(P_), np.zeros(3),
                             np.zeros((3, 3)), np.zeros((3, 3)))
        tid, seen, v, P = info.track_id, info.frames_seen, info.velocity, info.velocity_cov
        ld.track_id = int(tid)
        ld.frames_seen = int(seen)
        ld.obstacle_velocity.x = float(v[0])
        ld.obstacle_velocity.y = float(v[1])
        ld.obstacle_velocity.z = float(v[2])
        # Latency-compensation fields. Guarded on the attribute so a message
        # package built before they existed still publishes the four fields
        # above — the consumer treats the missing ones as "no estimate".
        if hasattr(ld, 'obstacle_acceleration'):
            a = info.acceleration
            ld.obstacle_acceleration.x = float(a[0])
            ld.obstacle_acceleration.y = float(a[1])
            ld.obstacle_acceleration.z = float(a[2])
            ld.position_covariance = [float(x) for x in np.asarray(info.position_cov).ravel()]
            ld.position_velocity_covariance = [float(x) for x in np.asarray(info.pos_vel_cov).ravel()]
        ld.velocity_covariance = np.asarray(P, dtype=np.float64).ravel()
        if tid:
            n += 1
    return n


def no_obs_warn(
    logger: Any,
    last_warn_t: float,
    throttle_s: float,
    fallback: float,
    mode: str,
) -> float:
    """Emit a throttled debug log when no valid obstacle point is found.

    Parameters
    ----------
    logger:
        ROS 2 logger obtained from ``node.get_logger()``.
    last_warn_t:
        Timestamp (``time.monotonic()``) of the previous emission.
    throttle_s:
        Minimum interval in seconds between successive log lines.
    fallback:
        Fallback distance, included in the message for diagnostic clarity.
    mode:
        Pipeline label shown in the log (e.g. ``'CP'``).

    Returns
    -------
    float
        Updated ``last_warn_t`` (advanced to *now* if the throttle elapsed,
        unchanged otherwise).
    """
    now = time.monotonic()
    if now - last_warn_t >= throttle_s:
        logger.debug(f'No near obstacle ({mode} mode). Fallback={fallback} m')
        return now
    return last_warn_t
