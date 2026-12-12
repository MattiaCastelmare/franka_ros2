"""Distance engine: depth frame → per-control-point obstacle distances.

Depth-space approach (Flacco et al., "A Depth Space Approach to Human-Robot Collision Avoidance"): each control
point is projected into the image, obstacle pixels are unprojected in the camera frame, and per-CP distances come
from a vectorised subtraction (the dilated search_exclusion_mask removes the robot body in 2D).

Dilation-margin compensation: the mask's pixel dilation pushes the first visible obstacle pixel beyond the robot
surface; with ee_source_mask and dilation_margins_px, compute() converts that margin to metres at each pixel's depth
(EE vs body margin) and subtracts it BEFORE the nearest-pixel selection, so an obstacle at the dilated border reads
≈ 0. Without either argument the legacy output.

Low-pass filter: per-CP EMA where a CLOSER measurement is taken immediately and only the recovery is smoothed.

Approach-spike rejection: a closer measurement implying an approach faster than v_max_approach (from the real
inter-frame dt) is rate-limited for one frame and held pending; next frame, if the obstacle stayed close it is
accepted (one frame of delay), if it recovered to baseline it was an outlier and is discarded.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, NamedTuple, Optional, Tuple

import numpy as np

from franka_experiments.utils.obstacle_clusters import label_points
from franka_experiments.utils.rate_scaling import ema_alpha_for


class ObstacleHit(NamedTuple):
    """One obstacle point seen by one control point (one future HOCBF row)."""
    distance:   float                 # surface gap [m]
    point:      Optional[np.ndarray]  # obstacle point, BASE frame
    direction:  Optional[np.ndarray]  # unit n_hat, obstacle -> control point
    cluster_id: int                   # label of the connected component; -1 = none
    # RAW range from the camera to this obstacle point, camera frame [m] — the
    # depth-space Z of the winning pixel, before the radius/margin subtraction
    # that makes `distance` a surface gap. None when unavailable (mirrors
    # `point`/`direction`). See sensor_range_uncertainty's docstring for why
    # this must be the camera-frame Z and not a base-frame Euclidean distance.
    range_m: Optional[float] = None


@dataclass
class ControlPointResult:
    """Immutable result of distance computation for one control point."""
    point:    np.ndarray
    seg_idx:  int
    cp_idx:   int
    radius:   float
    start_link: str
    end_link:   str
    distance: float = float('inf')
    direction: Optional[np.ndarray] = None
    closest_obstacle_point: Optional[np.ndarray] = None
    closest_pixel: Optional[Tuple[int, int]] = None
    # Cluster of the global-argmin point above; -1 unless multi_obstacle_k > 1.
    cluster_id: int = -1
    # Nearest point of each OTHER cluster, ascending distance, at most k-1.
    # Always empty with multi_obstacle_k = 1.
    extras: List[ObstacleHit] = field(default_factory=list)
    # RAW range to closest_obstacle_point, camera frame [m]. See ObstacleHit.
    range_m: Optional[float] = None

    @property
    def obstacles(self) -> List[ObstacleHit]:
        """Every obstacle entry of this CP, nearest first, length <= k.

        Rank 0 is built from the fields above, so it is whatever the LPF made
        of the global argmin — with k = 1 this list is exactly today's result.
        """
        if not np.isfinite(self.distance):
            return []
        return [ObstacleHit(self.distance, self.closest_obstacle_point,
                            self.direction, self.cluster_id, self.range_m)
               ] + list(self.extras)


@dataclass
class ObstacleCloud:
    """The obstacle pixels of ONE frame, exactly as the distance pass selected them.

    Not used by the distance computation at all — this is a read-only export so
    a second consumer (``utils.obstacle_clusters``, and through it the obstacle
    tracker) can group the SAME pixels into objects without re-reading the depth
    image, re-applying the exclusion mask or re-running the depth-range filter.
    Sharing the selection is the point: a tracker built on a slightly different
    pixel set would report velocities for obstacles the barrier never saw.

    ``p_cam`` / ``u`` / ``v`` are index-aligned views of the engine's own
    arrays, so populating this costs three reference assignments and no copy.

    Attributes:
        p_cam: (N, 3) float32 obstacle points in CAMERA frame [m].
        u: (N,) int32 full-resolution pixel column of each point.
        v: (N,) int32 full-resolution pixel row of each point.
        step: ROI subsampling stride the pixels were drawn with. Consecutive
            samples are ``step`` apart in full-resolution coordinates, which any
            connectivity analysis downstream has to know about.
        stamp: [s] capture time of the depth frame, or None when the caller did
            not supply one. A tracker differentiates positions, so it needs the
            CAPTURE clock, not the receipt clock.
        labels: (N,) int64 connected-component label of each point, or None.
            Set only with multi_obstacle_k > 1, where the engine labels the
            pixels itself; ``cluster_obstacles`` then reuses them instead of
            labelling again, so a row's cluster_id and the tracker's cluster
            name the same object.
    """

    p_cam: np.ndarray
    u:     np.ndarray
    v:     np.ndarray
    step:  int
    stamp: Optional[float] = None
    labels: Optional[np.ndarray] = None


#: Depth images on this stack are uint16 MILLIMETRES. One constant, used by
#: both the projection and the depth gate: the two comparing depths on
#: different scales would make the gate silently classify every pixel as "in
#: front", i.e. disable the robot mask entirely.
_DEPTH_TO_M = np.float32(0.001)


#: Depth images on this stack are uint16 MILLIMETRES. One constant, used by
#: both the projection and the depth gate: the two comparing depths on
#: different scales would make the gate silently classify every pixel as "in
#: front", i.e. disable the robot mask entirely.
_DEPTH_TO_M = np.float32(0.001)


class DistanceEngine:
    """Depth-space per-CP distance engine with conservative LPF output."""

    def __init__(self, distance_cfg: dict, logger=None):
        self._cfg = distance_cfg
        self._log = logger

        self.min_depth  = float(distance_cfg['min_depth_m'])
        self.max_depth  = float(distance_cfg['max_depth_m'])
        # Floor of the workspace in the base frame [m]: obstacle pixels below it are the
        # surface the robot stands on (table, mounting plate), not obstacles. None = off.
        _z = distance_cfg.get('min_obstacle_z_m')
        self.min_obstacle_z = None if _z is None else float(_z)
        self._lpf_alpha = float(distance_cfg.get('lpf_alpha', 0.5))
        # Rate-independent form of the same filter: with lpf_tau_s alpha comes from the real inter-frame interval, so the
        # lag does not depend on the camera rate. 0 / absent = the legacy per-frame alpha.
        self._lpf_tau_s = float(distance_cfg.get('lpf_tau_s', 0.0) or 0.0)
        # Fallback alpha for the frames that carry no usable dt (the first one,
        # a duplicate stamp, a stall). Zero would not do: alpha <= 0 disables
        # the whole smoothing pass, approach rate-limit included, and one
        # unstamped frame must not open that door.
        self._lpf_alpha_nominal = ema_alpha_for(
            self._lpf_tau_s,
            1.0 / float(distance_cfg.get('lpf_nominal_rate_hz', 30.0) or 30.0))
        if self._lpf_tau_s > 0.0 and self._log is not None:
            self._log.info(
                f'distance EMA: tau={self._lpf_tau_s * 1e3:.0f} ms '
                f'(rate-independent); legacy lpf_alpha={self._lpf_alpha:.2f} '
                f'ignored, fallback alpha={self._lpf_alpha_nominal:.2f}')

        # Approach-spike rejection: above v_max_approach [m/s] a closer measurement is rate-limited and confirmed or
        # discarded next frame. A pending CP is an outlier only if d_raw recovered within max(frac*d_pre, abs) of its
        # pre-spike value; anything else is accepted.
        self._v_max_approach       = float(distance_cfg.get('lpf_v_max_approach', 2.0))
        self._outlier_recover_frac = float(distance_cfg.get('lpf_outlier_recover_frac', 0.10))
        self._outlier_recover_abs  = float(distance_cfg.get('lpf_outlier_recover_abs', 0.03))

        # ── Depth-gated exclusion (mask.depth_gate_*) ───────────────────
        # 0 disables the gate and restores the pure 2D silhouette exactly, which
        # is the pre-change behaviour and the fallback when no depth buffer is
        # supplied.
        self._depth_gate_tol = float(distance_cfg.get('depth_gate_tol_m', 0.0))
        # Systematic model-minus-measurement offset of the robot's own surface,
        # SUBTRACTED from the model depth before the gate compares. See the long
        # note at the comparison: with a biased model the tolerance alone cannot
        # separate "the arm" from "in front of the arm", and widening the
        # tolerance to cover the bias blinds the pipeline by the same amount.
        self._depth_gate_bias = float(distance_cfg.get('depth_gate_bias_m', 0.0))
        #: Pixels kept as obstacle candidates that sit at the robot's own
        #: surface — the arm read as an obstacle. DIAGNOSTIC, see the gate.
        self.last_self_leak_px: int = 0

        self._grid_roi: Optional[tuple] = None
        self._grid_ug:  Optional[np.ndarray] = None
        self._grid_vg:  Optional[np.ndarray] = None

        # LPF state: (seg_idx, cp_idx) → (d_smooth, dir_smooth)
        self._lpf: Dict[Tuple[int, int], Tuple[float, Optional[np.ndarray]]] = {}
        # Pending suspicious-jump state: (seg_idx, cp_idx) → (d_pre, d_susp).
        # Presence of a key ⇒ that CP is awaiting 1-frame confirmation.
        self._pending: Dict[Tuple[int, int], Tuple[float, float]] = {}

        # Bounded hold: a CP without a finite measurement holds its last smoothed value, at most iso_distance_hold_max_s
        # (seconds from the real dt; frames at the configured rate without a stamp). Past it the entry goes out with
        # direction = None, i.e. valid = False: a stale row looks like knowledge. <= 0 disables the bound.
        self._hold_max_s = float(distance_cfg.get('iso_distance_hold_max_s', 0.0))
        self._hold_age: Dict[Tuple[int, int], float] = {}
        self._hold_dt_fallback = 1.0 / max(
            float(distance_cfg.get('assumed_frame_rate_hz', 30.0)), 1e-6)
        # Timestamp [s] of the previous processed frame, for the REAL dt.
        self._prev_stamp: Optional[float] = None

        # Obstacle point-cloud export for the tracker pipeline. OFF by default:
        # with the flag off nothing is stored and this class behaves exactly as
        # before, which is what keeps the CBF rows bit-identical.
        self._export_cloud = bool(distance_cfg.get('export_obstacle_cloud', False))
        self.last_obstacle_cloud: Optional[ObstacleCloud] = None

        # Top-k obstacle points per CP, one per connected cluster
        # (perception.multi_obstacle_k). 1 = today's single global argmin: no
        # labelling, no extras, output bit-identical. The horizon and the row
        # cap prune only the EXTRA rows (rank >= 1); a CP's own nearest point is
        # never dropped, so k > 1 can add rows but never remove one k = 1 had.
        self._multi_k        = max(1, int(distance_cfg.get('multi_obstacle_k', 1)))
        self._multi_max_rows = int(distance_cfg.get('multi_obstacle_max_rows', 24))
        self._multi_horizon  = float(distance_cfg.get('multi_obstacle_horizon', np.inf))
        self._multi_connectivity = int(distance_cfg.get('multi_obstacle_connectivity', 8))
        self._multi_depth_jump   = float(distance_cfg.get('multi_obstacle_depth_jump_m', 0.10))

    def compute(
        self,
        depth: np.ndarray,
        cx_f32: np.float32,
        cy_f32: np.float32,
        fx_inv_f32: np.float32,
        fy_inv_f32: np.float32,
        R_base_f32: np.ndarray,
        t_base_f32: np.ndarray,
        control_points: List[dict],
        x: np.ndarray,
        y: np.ndarray,
        step: int,
        search_exclusion_mask: Optional[np.ndarray],
        transforms: Optional[dict] = None,  # kept for API compatibility
        ee_source_mask: Optional[np.ndarray] = None,            # bool (H, W)
        dilation_margins_px: Optional[Tuple[int, int]] = None,  # (margin_body_px, margin_ee_px)
        frame_stamp: Optional[float] = None,                    # frame time [s] for REAL dt
        robot_depth: Optional[np.ndarray] = None,               # (H, W) float, +inf off-robot
        halo_factor: Optional[np.ndarray] = None,               # (H, W) [0, 1] share of the margin
    ) -> Tuple[Optional[List[ControlPointResult]], int]:
        """Depth-space CP distance pipeline with LPF smoothing. Returns (results, n_obstacle_pixels) or (None, 0).
        frame_stamp [s] gives the real inter-frame dt for the spike rate-limit (None disables it).
        """
        if depth is None or not control_points:
            return None, 0

        # REAL inter-frame dt from consecutive stamps (jitter-aware).  Updated
        # here so BOTH _lpf_pass call sites below see a consistent dt, and the
        # very first frame (or a missing stamp) yields dt=None → legacy path.
        dt: Optional[float] = None
        if frame_stamp is not None and self._prev_stamp is not None:
            dt = frame_stamp - self._prev_stamp
        self._prev_stamp = frame_stamp

        cp_positions = np.array([cp['point']  for cp in control_points], dtype=np.float32)
        radii        = np.array([cp['radius'] for cp in control_points], dtype=np.float32)

        # ── Step 1: pixel grid (cached by ROI key) ────────────────────────
        roi_key = (int(x[0]), int(x[1]), int(y[0]), int(y[1]), int(step))
        if self._grid_roi != roi_key:
            _vg, _ug = np.mgrid[roi_key[2]:roi_key[3]:roi_key[4],
                                 roi_key[0]:roi_key[1]:roi_key[4]]
            self._grid_ug  = _ug.ravel().astype(np.int32)
            self._grid_vg  = _vg.ravel().astype(np.int32)
            self._grid_roi = roi_key
        ug = self._grid_ug
        vg = self._grid_vg

        # ── Step 2: search exclusion mask ────────────────────────────────
        if search_exclusion_mask is not None:
            excluded = search_exclusion_mask[vg, ug]
            if robot_depth is not None and self._depth_gate_tol > 0.0:
                # Depth-gated exclusion: the silhouette says WHERE the robot is, not how far, so a 2D mask would discard a
                # hand held in front of the arm. A pixel is the robot only if it is AT the robot's surface; anything
                # clearly IN FRONT is kept:
                #
                #     keep if   depth  <  robot_depth − bias − tol
                #
                # Behind the surface stays excluded (unobservable, and holes in the sparse depth buffer would become
                # phantoms). tol is the SPREAD of the model-vs-depth residual (calibration, not sensor noise); bias its
                # MEDIAN, which moves with sample_points_per_link (the model's front surface is biased far by the
                # sampling density). Only the sum matters; read the median off the calibration_check line
                # (mask.depth_gate_bias_m, positive when the residual is negative).
                z_rob = robot_depth[vg, ug] - self._depth_gate_bias
                depth_here = depth[vg, ug].astype(np.float32) * _DEPTH_TO_M
                in_front = (depth_here > 0) & (depth_here < z_rob - self._depth_gate_tol)
                excluded = excluded & ~in_front
                # DIAGNOSTIC: pixels the mask did not exclude that sit AT the robot's own surface (the robot read as an
                # obstacle). The gate can only un-exclude, so a leak is always the silhouette's.
                self.last_self_leak_px = int(np.count_nonzero(
                    (~excluded) & np.isfinite(z_rob)
                    & (np.abs(depth_here - z_rob) <= self._depth_gate_tol)))
            keep   = ~excluded
            ug, vg = ug[keep], vg[keep]

        # Sample the EE-vs-body provenance with the SAME (vg, ug) indices used
        # for Z below, so it stays index-aligned with p_cam through Step 4.
        ee_src = ee_source_mask[vg, ug] if ee_source_mask is not None else None
        h_fac = halo_factor[vg, ug] if halo_factor is not None else None

        # ── Step 3: depth filter ──────────────────────────────────────────
        Z     = depth[vg, ug].astype(np.float32) * _DEPTH_TO_M
        valid = (Z >= self.min_depth) & (Z <= self.max_depth)
        ug, vg, Z = ug[valid], vg[valid], Z[valid]
        if ee_src is not None:
            ee_src = ee_src[valid]   # same boolean filter as Z/ug/vg
        if h_fac is not None:
            h_fac = h_fac[valid]

        if ug.size == 0:
            # No obstacle pixel survived: publish an EMPTY cloud rather than
            # leaving the previous frame's in place. A stale cloud would let the
            # tracker keep feeding a vanished obstacle to its filters.
            if self._export_cloud:
                self.last_obstacle_cloud = ObstacleCloud(
                    p_cam=np.empty((0, 3), dtype=np.float32),
                    u=np.empty(0, dtype=np.int32), v=np.empty(0, dtype=np.int32),
                    step=int(step), stamp=frame_stamp)
            return self._lpf_pass(self._empty_results(control_points), dt), 0

        # ── Step 4: unproject obstacle pixels to CAMERA frame ─────────────
        # Working in camera frame avoids transforming every pixel to base frame.
        p_cam = np.empty((ug.size, 3), dtype=np.float32)
        p_cam[:, 0] = (ug.astype(np.float32) - cx_f32) * (Z * fx_inv_f32)
        p_cam[:, 1] = (vg.astype(np.float32) - cy_f32) * (Z * fy_inv_f32)
        p_cam[:, 2] = Z

        # ── Step 4 (optional): drop the workspace floor ───────────────────
        # Seen from the camera the table the robot stands on is one big obstacle a few
        # centimetres under the base, closer to the shoulder than d_safe: without this the
        # barrier pushes the arm away from it with nothing else in the cell.
        if self.min_obstacle_z is not None:
            z_base = p_cam @ R_base_f32[2, :] + t_base_f32[2]
            above = z_base >= self.min_obstacle_z
            if not above.all():
                ug, vg, Z, p_cam = ug[above], vg[above], Z[above], p_cam[above]
                if ee_src is not None:
                    ee_src = ee_src[above]
                if h_fac is not None:
                    h_fac = h_fac[above]
                if ug.size == 0:
                    if self._export_cloud:
                        self.last_obstacle_cloud = ObstacleCloud(
                            p_cam=np.empty((0, 3), dtype=np.float32),
                            u=np.empty(0, dtype=np.int32), v=np.empty(0, dtype=np.int32),
                            step=int(step), stamp=frame_stamp)
                    return self._lpf_pass(self._empty_results(control_points), dt), 0

        # ── Step 4 (multi-obstacle only): connected-component labels ──────
        # The labelling the tracker clusters with (obstacle_clusters.
        # label_points, same u/v/z/step), computed ONCE per frame here because
        # the distances need it first; exported on the cloud below and reused
        # by cluster_obstacles. k = 1 skips this entirely.
        labels = order = starts = ends = None
        if self._multi_k > 1:
            _, labels = label_points(ug, vg, Z, step=step,
                                     connectivity=self._multi_connectivity,
                                     depth_jump=self._multi_depth_jump)
            labels = np.asarray(labels, dtype=np.int64)
            # Sorted once; per CP the per-cluster minimum is then one reduceat.
            # connected_components labels are dense (0..n-1, none empty), so
            # sorted segment i IS label i.
            order  = np.argsort(labels, kind='stable')
            starts = np.flatnonzero(np.r_[True, np.diff(labels[order]) != 0])
            ends   = np.r_[starts[1:], labels.size]

        # ── Step 4a: export the selection (opt-in, no copy) ───────────────
        # p_cam/ug/vg here are the obstacle mask in its sparse form: every pixel
        # that survived the exclusion mask AND the depth-range filter, already
        # unprojected. Handed to the tracker as-is so both pipelines reason
        # about the identical pixel set.
        if self._export_cloud:
            self.last_obstacle_cloud = ObstacleCloud(
                p_cam=p_cam, u=ug, v=vg, step=int(step), stamp=frame_stamp,
                labels=labels)

        # Step 4b: the mask's pixel dilation in metres at each obstacle pixel's depth (EE or body margin per pixel),
        # subtracted in Step 6. Skipped (legacy output) unless both inputs are given.
        if ee_src is not None and dilation_margins_px is not None:
            # margin_px: (N_pix,) — margin_ee_px where ee_src True, else margin_body_px
            margin_px = np.where(ee_src, dilation_margins_px[1], dilation_margins_px[0])
            if h_fac is not None:
                # halo_margin_mode 'border': only the pixels next to the halo owe it (MaskBuilder)
                margin_px = margin_px * h_fac
            # SIMPLIFICATION: use fx_inv only (not the fx/fy average).  fx≈fy for the
            # RealSense cameras used in this project, so the metric error is
            # negligible; revisit if a camera with anisotropic focals is adopted.
            margin_m = margin_px.astype(np.float32) * Z * fx_inv_f32
        else:
            margin_m = np.float32(0.0)   # scalar → natural broadcast, no-op

        # ── Step 5: project CPs into camera frame ─────────────────────────
        # R_base maps base→camera (rotation part of extrinsic).
        # cp_cam[i] = R_base.T @ (cp_base[i] − t_base)
        R_c2b  = R_base_f32.T                                            # (3, 3)
        cp_cam = (R_c2b @ (cp_positions.T - t_base_f32[:, None])).T     # (N_CP, 3)

        # Step 6: per-CP nearest obstacle by vectorised subtraction. margin_m is 0.0 or an (N_pix,) array aligned with
        # p_cam; subtracted BEFORE argmin (it can change which pixel wins), np.maximum(..., 0.0) last.
        results: List[ControlPointResult] = []
        for i, cp in enumerate(control_points):
            diff    = p_cam - cp_cam[i]                          # (N_pix, 3)
            dist_3d = np.sqrt((diff * diff).sum(axis=1))         # (N_pix,)
            surface = np.maximum(dist_3d - radii[i] - margin_m, np.float32(0.0))

            best     = int(surface.argmin())
            min_dist = float(surface[best])

            if np.isfinite(min_dist):
                obs_pt_cam  = p_cam[best]
                obs_pt_base = R_base_f32 @ obs_pt_cam + t_base_f32
                vec  = cp['point'].astype(np.float64) - obs_pt_base.astype(np.float64)
                norm = float(np.linalg.norm(vec))
                direction = (vec / norm).astype(np.float32) if norm > 1e-9 \
                            else np.zeros(3, np.float32)
                obs_pix = (int(ug[best]), int(vg[best]))
                # RAW camera-frame depth of the winning pixel, i.e. Z as read
                # by the sensor before the radius/margin subtraction that
                # makes `distance` a surface gap. Exactly the quantity
                # sensor_range_uncertainty's noise model is derived against.
                range_m = float(obs_pt_cam[2])
            else:
                obs_pt_base = None
                direction   = None
                obs_pix     = None
                range_m     = None

            cid, extras = -1, []
            if labels is not None and np.isfinite(min_dist):
                cid    = int(labels[best])
                extras = self._cluster_extras(
                    surface, cid, order, starts, ends, p_cam,
                    R_base_f32, t_base_f32, cp['point'])

            results.append(ControlPointResult(
                point=cp['point'],
                seg_idx=cp['seg_idx'],
                cp_idx=cp['cp_idx'],
                radius=cp['radius'],
                start_link=cp['start_link'],
                end_link=cp['end_link'],
                distance=min_dist,
                direction=direction,
                closest_obstacle_point=obs_pt_base,
                closest_pixel=obs_pix,
                cluster_id=cid,
                extras=extras,
                range_m=range_m,
            ))

        if self._multi_k > 1:
            self._cap_extra_rows(results)

        # ── Step 7: apply conservative low-pass filter ────────────────────
        return self._lpf_pass(results, dt), int(ug.size)

    # ── Multi-obstacle rows ───────────────────────────────────────────────

    def _cluster_extras(self, surface, cid0, order, starts, ends, p_cam,
                        R_base_f32, t_base_f32, cp_point) -> List[ObstacleHit]:
        """Nearest point of each cluster other than ``cid0``, best k-1.

        One entry per cluster by construction (the per-cluster minimum), so two
        points of the same object can never become two rows. Entries past the
        obstacle horizon are dropped here; the global row cap is applied later
        in :meth:`_cap_extra_rows`, once every CP is known.
        """
        mins = np.minimum.reduceat(surface[order], starts)   # (n_labels,)
        mins[cid0] = np.inf                                   # rank 0's cluster
        n_take = min(self._multi_k - 1, int(mins.size))
        out: List[ObstacleHit] = []
        for lb in np.argsort(mins, kind='stable')[:n_take]:
            d = float(mins[lb])
            if not np.isfinite(d) or d > self._multi_horizon:
                break                                         # ascending: done
            sl = order[starts[lb]:ends[lb]]
            j  = int(sl[int(surface[sl].argmin())])
            obs_pt_base = R_base_f32 @ p_cam[j] + t_base_f32
            vec  = cp_point.astype(np.float64) - obs_pt_base.astype(np.float64)
            norm = float(np.linalg.norm(vec))
            direction = (vec / norm).astype(np.float32) if norm > 1e-9 \
                        else np.zeros(3, np.float32)
            out.append(ObstacleHit(d, obs_pt_base, direction, int(lb),
                                   float(p_cam[j][2])))
        return out

    def _cap_extra_rows(self, results: List[ControlPointResult]) -> None:
        """Keep at most ``multi_obstacle_max_rows`` rows in total, nearest first.

        Only extras compete for the budget: every CP's own nearest point is a
        row k = 1 already had, and trading it for another CP's second-nearest
        would delete a barrier. Ties break on (seg_idx, cp_idx, rank), so the
        surviving set — and the n_c OSQP sees — is deterministic.
        """
        n_primary = sum(1 for r in results if np.isfinite(r.distance))
        budget = max(self._multi_max_rows - n_primary, 0)
        ranked = sorted((h.distance, r.seg_idx, r.cp_idx, rank, i)
                        for i, r in enumerate(results)
                        for rank, h in enumerate(r.extras))
        keep = {(i, rank) for _, _, _, rank, i in ranked[:budget]}
        for i, r in enumerate(results):
            r.extras = [h for rank, h in enumerate(r.extras) if (i, rank) in keep]

    # ── Low-pass filter ───────────────────────────────────────────────────

    def _lpf_pass(
        self,
        results: List[ControlPointResult],
        dt: Optional[float] = None,
    ) -> List[ControlPointResult]:
        """Conservative EMA (closer instantly, recovery smoothed) with approach-spike rejection (see the module
        docstring). dt is the real inter-frame interval [s]; None/≤0 skips the rate limit.
        """
        dt_valid = dt is not None and dt > 1e-4   # guard div-by-0 / dup stamps
        alpha = self._alpha_for(dt if dt_valid else None)
        if alpha <= 0.0:
            return results

        smoothed: List[ControlPointResult] = []
        for r in results:
            key  = (r.seg_idx, r.cp_idx)
            prev = self._lpf.get(key)

            if prev is None:
                if np.isfinite(r.distance):
                    self._lpf[key] = (r.distance, r.direction)
                smoothed.append(r)
                continue

            d_prev, dir_prev = prev

            if not np.isfinite(r.distance):
                # No valid measurement: hold last smoothed value (pending left
                # intact — it resolves when a finite measurement next arrives).
                # The hold is BOUNDED: past _hold_max_s the direction is dropped
                # so the entry is published invalid instead of carrying a stale
                # distance forward forever. See the note in __init__.
                age = self._hold_age.get(key, 0.0) + (
                    dt if dt_valid else self._hold_dt_fallback)
                self._hold_age[key] = age
                expired = 0.0 < self._hold_max_s < age
                if expired and dir_prev is not None:
                    self._log_hold_expired(r, d_prev, age)
                smoothed.append(ControlPointResult(
                    point=r.point, seg_idx=r.seg_idx, cp_idx=r.cp_idx,
                    radius=r.radius, start_link=r.start_link, end_link=r.end_link,
                    distance=d_prev,
                    direction=None if expired else dir_prev,
                    closest_obstacle_point=None, closest_pixel=None,
                    # No fresh pixel this frame, so no fresh raw range either —
                    # same treatment as closest_obstacle_point/closest_pixel
                    # above. A held range_m would misrepresent THIS frame's
                    # sensor noise as if it had actually been re-measured.
                    range_m=None,
                ))
                continue
            # A finite measurement clears the hold clock for this CP.
            self._hold_age.pop(key, None)

            # Direction: always EMA-smoothed to avoid flip discontinuities
            dir_new = self._smooth_direction(dir_prev, r.direction, alpha)

            pend = self._pending.get(key)
            if pend is not None:
                # ── Resolve a pending suspicious jump (1-frame confirmation) ──
                d_pre, d_susp = pend
                del self._pending[key]
                recover_tol = max(self._outlier_recover_frac * d_pre,
                                  self._outlier_recover_abs)
                if r.distance >= d_pre - recover_tol:
                    # Recovered to baseline → isolated OUTLIER: rewind to d_pre
                    # and continue with the standard asymmetric logic on d_raw
                    # (which is ≈ d_pre here, so velocity is no longer suspect).
                    if r.distance < d_pre:
                        d_new = r.distance
                    else:
                        d_new = alpha * d_pre + (1.0 - alpha) * r.distance
                    self._log_jump('outlier-discarded', r, d_pre, r.distance, dt, d_new)
                else:
                    # Stayed close (or closer) → CONFIRMED real: accept raw now.
                    d_new = r.distance
                    self._log_jump('confirmed', r, d_pre, r.distance, dt, d_new)
                self._lpf[key] = (d_new, dir_new)
                smoothed.append(self._mk_result(r, d_new, dir_new))
                continue

            # ── Normal path ───────────────────────────────────────────────────
            if r.distance < d_prev:
                # Approach branch: gate on implied speed to catch single-frame
                # spikes.  Below threshold (or no dt) → raw immediately, exactly
                # as before.  Above threshold → rate-limit + start pending.
                v_impl = (d_prev - r.distance) / dt if dt_valid else 0.0
                if dt_valid and v_impl > self._v_max_approach:
                    d_new = max(d_prev - self._v_max_approach * dt, r.distance)
                    self._pending[key] = (d_prev, r.distance)
                    self._log_jump('rate-limited', r, d_prev, r.distance, dt, d_new,
                                   v_impl=v_impl)
                else:
                    d_new = r.distance
            else:
                # Obstacle moving away → smooth to avoid acting on sensor noise
                d_new = alpha * d_prev + (1.0 - alpha) * r.distance

            self._lpf[key] = (d_new, dir_new)
            smoothed.append(self._mk_result(r, d_new, dir_new))

        return smoothed

    def _alpha_for(self, dt: Optional[float]) -> float:
        """The EMA weight on history for this frame: the legacy constant without ``lpf_tau_s``, else from the measured
        interval (or the nominal rate when the interval is unusable).
        """
        if self._lpf_tau_s <= 0.0:
            return self._lpf_alpha
        a = ema_alpha_for(self._lpf_tau_s, dt) if dt is not None else 0.0
        return a if a > 0.0 else self._lpf_alpha_nominal

    @staticmethod
    def _smooth_direction(dir_prev, dir_raw, alpha):
        """EMA-smooth + renormalise a unit direction (unchanged legacy math)."""
        if dir_prev is not None and dir_raw is not None:
            d = alpha * dir_prev + (1.0 - alpha) * dir_raw
            n = float(np.linalg.norm(d))
            return (d / n).astype(np.float32) if n > 1e-9 else dir_raw
        return dir_raw

    @staticmethod
    def _mk_result(r: ControlPointResult, distance: float, direction) -> ControlPointResult:
        return ControlPointResult(
            point=r.point, seg_idx=r.seg_idx, cp_idx=r.cp_idx,
            radius=r.radius, start_link=r.start_link, end_link=r.end_link,
            distance=distance, direction=direction,
            closest_obstacle_point=r.closest_obstacle_point,
            closest_pixel=r.closest_pixel,
            cluster_id=r.cluster_id, extras=r.extras,
            range_m=r.range_m,
        )

    def _log_hold_expired(self, r, d_prev, age):
        """Fires once per CP per expiry (the flag is edge-triggered by dir_prev
        going None on the next hold), so it is not throttled: an expiry is a
        perception dropout long enough to matter and every one is worth a line.
        """
        if self._log is None:
            return
        self._log.warning(
            f'RTDDIAG hold expired CP=({r.seg_idx},{r.cp_idx}) held '
            f'd={d_prev:.3f} m for {age * 1e3:.0f} ms > '
            f'{self._hold_max_s * 1e3:.0f} ms -> published INVALID. The '
            f'obstacle left the image, or this CP fell into a mask hole.')

    def _log_jump(self, outcome, r, d_prev, d_raw, dt, d_new, v_impl=None):
        """RTDDIAG line for suspicious-approach events (rate-limit / confirm / discard); rare, so not throttled."""
        if self._log is None:
            return
        v_txt = f'{v_impl:.2f}' if v_impl is not None else '   —'
        dt_ms = f'{dt * 1e3:.1f}' if dt is not None else '—'
        self._log.warning(
            f'RTDDIAG approach-jump [{outcome}] CP=({r.seg_idx},{r.cp_idx}) '
            f'v_impl={v_txt} m/s dt={dt_ms} ms '
            f'd_prev={d_prev:.3f} d_raw={d_raw:.3f} -> d_out={d_new:.3f} m')

    def invalidate_grid_cache(self):
        """Force pixel-grid rebuild on the next compute() call."""
        self._grid_roi = None

    def reset_lpf(self):
        """Clear all LPF state (call on camera resolution change)."""
        self._lpf.clear()
        self._pending.clear()
        self._hold_age.clear()
        self._prev_stamp = None

    @staticmethod
    def _empty_results(control_points: List[dict]) -> List[ControlPointResult]:
        return [ControlPointResult(
            point=cp['point'],
            seg_idx=cp['seg_idx'],
            cp_idx=cp['cp_idx'],
            radius=cp['radius'],
            start_link=cp['start_link'],
            end_link=cp['end_link'],
        ) for cp in control_points]
