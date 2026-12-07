"""Kalman filter bank for four 3D arm keypoints.

Each keypoint is estimated independently with a 6D constant-velocity state:
    [x, y, z, vx, vy, vz]

Constant-velocity transition model:
    p(k+1) = p(k) + v(k) * dt
    v(k+1) = v(k)

White acceleration noise model:
    Q = G G^T sigma_a^2

The filter receives only 3D position measurements. When a measurement is
invalid (low visibility, zero depth, NaN or Inf) or fails the Mahalanobis
gate, the corresponding filter performs prediction only.

A measurement may carry its own 3x3 covariance instead of the isotropic
R = sigma_m^2 I, e.g. a depth that is only known along the camera ray.

Given the origin of the camera rays, a measurement the gate rejects still
updates the filter with its bearing (see _bearing_update): the pixel of an
RGB-D point is right far more often than its depth.
"""

from __future__ import annotations
from typing import Sequence
import numpy as np

from franka_experiments.utils.math_utils import across_basis, chi2_3_to_chi2_2


class ArmKalmanFilter:
    """Four independent 3D constant-velocity Kalman filters.

    Parameters are expressed in SI units when input positions are in metres:
    - ``process_accel_std``: expected unmodelled acceleration in m/s², one value for
      every keypoint or one per keypoint (the hand accelerates more than the shoulder).
    - ``measurement_std``: standard deviation of the 3D measurement in m.
    """

    DEFAULT_KEYPOINT_NAMES = ("shoulder", "elbow", "wrist", "index")
    STATE_SIZE = 6
    MEASUREMENT_SIZE = 3

    def __init__(
        self,
        dt: float = 1.0 / 30.0,
        process_accel_std: float | Sequence[float] = 2.0,
        measurement_std: float = 0.02,
        initial_position_std: float = 0.05,
        initial_velocity_std: float = 1.0,
        visibility_threshold: float = 0.5,
        keypoint_names: Sequence[str] = DEFAULT_KEYPOINT_NAMES,
        mahalanobis_threshold: float = 11.34,
        confirm_updates: int = 1,
        init_segment_max: Sequence[float] | None = None,
        init_margin_m: float = 0.15,
        init_neighbour_age_s: float = 0.1,
        anchor_confirmed: bool = False,
        bearing_position_only: bool = False,
    ) -> None:
        """Outlier handling (the defaults keep the plain filter):

        - ``confirm_updates``: a keypoint is ``confirmed`` only after this many accepted
          measurements since its (re)initialisation; until then it is tentative.
        - ``init_segment_max``: max length of the three segments; a keypoint is not
          (re)initialised farther than that + ``init_margin_m`` from a confirmed neighbour
          updated within ``init_neighbour_age_s``.
        - ``anchor_confirmed``: limit_segments anchors only to confirmed neighbours.
        - ``bearing_position_only``: the bearing update of a gated measurement corrects the
          position only, never the velocity.
        """

        if len(keypoint_names) != 4:
            raise ValueError("Exactly four keypoint names are required.")
        if dt <= 0.0:
            raise ValueError("dt must be greater than zero.")
        accel_std = np.broadcast_to(np.asarray(process_accel_std, dtype=float), (len(keypoint_names),))
        if np.any(~np.isfinite(accel_std)) or np.any(accel_std < 0.0) or measurement_std <= 0.0:
            raise ValueError("Noise standard deviations must be positive.")

        self.keypoint_names = tuple(keypoint_names)
        self.num_keypoints = len(self.keypoint_names)
        self.visibility_threshold = float(visibility_threshold)
        self.process_accel_std = accel_std.copy()   # one per keypoint, shape (4,)
        self.measurement_std = float(measurement_std)
        self.initial_position_std = float(initial_position_std)
        self.initial_velocity_std = float(initial_velocity_std)
        self.mahalanobis_threshold = float(mahalanobis_threshold)

        # One state vector and one covariance matrix for each keypoint
        self.x = np.zeros((self.num_keypoints, self.STATE_SIZE), dtype=float) # shape (4, 6)
        self.P = np.zeros(
            (self.num_keypoints, self.STATE_SIZE, self.STATE_SIZE), dtype=float
        ) # shape (4, 6, 6)
        self.initialized = np.zeros(self.num_keypoints, dtype=bool)

        # We directly observe x, y and z, but not the velocities
        self.H = np.hstack(
            (np.eye(self.MEASUREMENT_SIZE), np.zeros((3, 3), dtype=float))
        ) # shape (3, 6)
        self.R = (self.measurement_std**2) * np.eye(self.MEASUREMENT_SIZE) # shape (3, 3)
        self.I = np.eye(self.STATE_SIZE) # shape (6, 6)

        self.dt = 0.0
        self.F = np.eye(self.STATE_SIZE) # shape (6, 6)
        self.Q = np.zeros((self.num_keypoints, self.STATE_SIZE, self.STATE_SIZE), dtype=float) # shape (4, 6, 6)

        self.innovation = np.zeros((self.num_keypoints, self.MEASUREMENT_SIZE), dtype=float)
        self.p_trace = np.zeros(self.num_keypoints, dtype=float)
        # Normalized innovation squared (chi^2_3 for a consistent filter), NaN without a measurement
        self.nis = np.full(self.num_keypoints, np.nan, dtype=float)
        self.gated = np.zeros(self.num_keypoints, dtype=bool)
        # Gated measurements whose bearing updated the filter (step with a ray_origin)
        self.bearing_only = np.zeros(self.num_keypoints, dtype=bool)
        self.bearing_threshold = (
            chi2_3_to_chi2_2(self.mahalanobis_threshold) if self.mahalanobis_threshold > 0.0
            else 0.0)
        self._ray_origin = None
        # Accepted measurements since the last (re)initialization
        self.update_count = np.zeros(self.num_keypoints, dtype=np.int64)
        # Time since the last accepted measurement (inf when uninitialized)
        self.since_update = np.full(self.num_keypoints, np.inf, dtype=float)

        if int(confirm_updates) < 1:
            raise ValueError("confirm_updates must be at least 1.")
        if init_segment_max is not None and len(init_segment_max) != self.num_keypoints - 1:
            raise ValueError("init_segment_max needs one length per segment.")
        self.confirm_updates = int(confirm_updates)
        self.init_segment_max = (None if init_segment_max is None
                                 else np.asarray(init_segment_max, dtype=float))
        self.init_margin_m = float(init_margin_m)
        self.init_neighbour_age_s = float(init_neighbour_age_s)
        self.anchor_confirmed = bool(anchor_confirmed)
        self.bearing_position_only = bool(bearing_position_only)
        # Measurements refused at initialisation (implausible against a neighbour), this step
        self.init_refused = np.zeros(self.num_keypoints, dtype=bool)

        self._set_dt(float(dt))

    def _set_dt(self, dt: float) -> None:
        """Update transition and process-noise matrices for a new time step."""
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be a finite value greater than zero.")

        self.dt = float(dt)
        dt2 = self.dt**2

        # Constant-velocity transition model
        self.F = np.eye(self.STATE_SIZE)
        self.F[0:3, 3:6] = self.dt * np.eye(3)

        # White acceleration noise model, one sigma_a per keypoint
        G = np.vstack((0.5 * dt2 * np.eye(3), self.dt * np.eye(3)))
        self.Q = (self.process_accel_std**2)[:, None, None] * (G @ G.T)

    def _initial_covariance(self) -> np.ndarray:
        return np.diag(
            [
                self.initial_position_std**2,
                self.initial_position_std**2,
                self.initial_position_std**2,
                self.initial_velocity_std**2,
                self.initial_velocity_std**2,
                self.initial_velocity_std**2,
            ]
        )

    def _initialize_keypoint(self, index: int, position: np.ndarray, R_custom: np.ndarray | None) -> None:
        self.x[index, 0:3] = position
        self.x[index, 3:6] = 0.0
        # One-point initialisation: the position is the measurement, the velocity unknown.
        # The textbook position prior would be R alone; initial_position_std on top of it
        # keeps the first frames conservative
        self.P[index] = self._initial_covariance()
        if R_custom is not None:
            self.P[index, 0:3, 0:3] += R_custom
        self.initialized[index] = True
        self.update_count[index] = 1
        self.since_update[index] = 0.0

    @property
    def confirmed(self) -> np.ndarray:
        """(4,) initialized keypoints with at least confirm_updates accepted measurements."""
        return self.initialized & (self.update_count >= self.confirm_updates)

    def _plausible_start(self, index: int, position: np.ndarray) -> bool:
        """False if a fresh confirmed neighbour is farther than its segment can span."""
        if self.init_segment_max is None:
            return True
        for neighbour in (index - 1, index + 1):
            if not 0 <= neighbour < self.num_keypoints:
                continue
            if not (self.confirmed[neighbour]
                    and self.since_update[neighbour] <= self.init_neighbour_age_s):
                continue
            span = self.init_segment_max[min(index, neighbour)] + self.init_margin_m
            if np.linalg.norm(position - self.x[neighbour, 0:3]) > span:
                return False
        return True

    def _predict_keypoint(self, index: int) -> None:
        if not self.initialized[index]:
            return

        self.x[index] = self.F @ self.x[index]
        self.P[index] = self.F @ self.P[index] @ self.F.T + self.Q[index]
        self.since_update[index] += self.dt

    def _update_keypoint(self, index: int, position: np.ndarray, R_custom: np.ndarray | None = None) -> bool:
        """Execute the update and return True if the measurement is accepted, False if rejected by the gate."""
        if not self.initialized[index]:
            if not self._plausible_start(index, position):
                self.init_refused[index] = True
                return False
            self._initialize_keypoint(index, position, R_custom)
            return True
        R = self.R if R_custom is None else R_custom

        innovation = position - self.H @ self.x[index]
        self.innovation[index] = innovation
        innovation_covariance = self.H @ self.P[index] @ self.H.T + R

        # --- INNOVATION GATE (Mahalanobis Distance) ---
        # D^2 = innovation^T * S^-1 * innovation
        inv_S_y = np.linalg.solve(innovation_covariance, innovation)
        mahalanobis_dist_sq = float(np.dot(innovation, inv_S_y))
        self.nis[index] = mahalanobis_dist_sq

        # If the Mahalanobis distance exceeds the threshold, discard the measurement
        if self.mahalanobis_threshold > 0.0 and mahalanobis_dist_sq > self.mahalanobis_threshold:
            self.gated[index] = True
            if self._ray_origin is not None:
                self.bearing_only[index] = self._bearing_update(index, position, R)
            return False

        self._correct(index, self.H, innovation, innovation_covariance, R)
        self.update_count[index] += 1
        self.since_update[index] = 0.0

        return True

    def _correct(self, index: int, H: np.ndarray, innovation: np.ndarray,
                 innovation_covariance: np.ndarray, R: np.ndarray,
                 position_only: bool = False) -> None:
        # K = P H^T S^-1, computed without explicitly inverting S
        PHt = self.P[index] @ H.T
        kalman_gain = np.linalg.solve(innovation_covariance.T, PHt.T).T
        if position_only:
            # Suboptimal gain, still a valid update: the Joseph form below holds for any K
            kalman_gain[3:6] = 0.0

        self.x[index] = self.x[index] + kalman_gain @ innovation

        # Joseph form: slightly longer than P=(I-KH)P, but numerically safer
        correction = self.I - kalman_gain @ H
        self.P[index] = (
            correction @ self.P[index] @ correction.T
            + kalman_gain @ R @ kalman_gain.T
        )

    def _bearing_update(self, index: int, position: np.ndarray, R: np.ndarray) -> bool:
        """Update with the bearing of a gated measurement; True if its own gate accepts it.

        A wrong depth moves a deprojected point along its camera ray only, so the
        direction b = (z - c)/|z - c| from the ray origin c is still a measurement. Placed
        at the predicted range rho, the point c + rho b differs from the prediction only
        across the predicted ray: that 2D difference is the innovation, with
        H = E^T [I 0] for E a basis across the ray. The across block of R is an angle
        error times the measured range, rescaled to rho. Gated with chi^2_2 at the
        probability of the 3D gate.
        """
        to_predicted = self.x[index, 0:3] - self._ray_origin
        to_measured = position - self._ray_origin
        rho, rho_measured = np.linalg.norm(to_predicted), np.linalg.norm(to_measured)
        if rho <= 0.0 or rho_measured <= 0.0:
            return False
        E = across_basis(to_predicted / rho)
        innovation = rho * (E.T @ to_measured) / rho_measured
        H = E.T @ self.H
        R_across = (rho / rho_measured) ** 2 * (E.T @ R @ E)
        innovation_covariance = H @ self.P[index] @ H.T + R_across
        nis = float(innovation @ np.linalg.solve(innovation_covariance, innovation))
        if nis > self.bearing_threshold:
            return False
        self._correct(index, H, innovation, innovation_covariance, R_across,
                      position_only=self.bearing_position_only)
        return True

    def step(
        self,
        positions: np.ndarray,
        visibilities: Sequence[float],
        depths: Sequence[float],
        dt: float | None = None,
        measurement_covariances: np.ndarray | None = None,
        ray_origin: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Run one filter cycle for all four keypoints.

        Args:
            positions: Array with shape ``(4, 3)`` containing measured XYZ.
            visibilities: Four MediaPipe visibility values.
            depths: Four depth values. A value ``<= 0`` is invalid.
            dt: Optional elapsed time since the previous call.
            measurement_covariances: Optional ``(4, 3, 3)`` per-keypoint
                measurement covariance; a keypoint whose block is not finite
                uses the default isotropic R.
            ray_origin: Optional origin of the camera rays (3,), in the frame of
                the positions. With it, a gated measurement still updates the
                filter with its bearing; the keypoint does not count as measured.

        Returns:
            ``filtered_positions`` with shape ``(4, 3)``;
            ``filtered_velocities`` with shape ``(4, 3)``;
            ``valid_mask`` with shape ``(4,)``.

        Notes:
            Until a keypoint receives its first valid measurement, no meaningful
            prediction is possible and its returned state is NaN.
        """
        
        positions_array = np.asarray(positions, dtype=float)
        visibility_array = np.asarray(visibilities, dtype=float)
        depth_array = np.asarray(depths, dtype=float)

        if positions_array.shape != (self.num_keypoints, 3):
            raise ValueError(
                f"positions must have shape ({self.num_keypoints}, 3), "
                f"received {positions_array.shape}."
            )
        if visibility_array.shape != (self.num_keypoints,):
            raise ValueError(
                f"visibilities must have shape ({self.num_keypoints},)."
            )
        if depth_array.shape != (self.num_keypoints,):
            raise ValueError(f"depths must have shape ({self.num_keypoints},).")
        if measurement_covariances is not None:
            measurement_covariances = np.asarray(measurement_covariances, dtype=float)
            if measurement_covariances.shape != (self.num_keypoints, 3, 3):
                raise ValueError(
                    f"measurement_covariances must have shape ({self.num_keypoints}, 3, 3)."
                )

        if dt is not None:
            self._set_dt(float(dt))

        # Reset per-step diagnostics (predict-only implies 0 innovation and no NIS)
        self.innovation.fill(0.0)
        self.nis.fill(np.nan)
        self.gated.fill(False)
        self.bearing_only.fill(False)
        self.init_refused.fill(False)
        self._ray_origin = None if ray_origin is None else np.asarray(ray_origin, dtype=float)

        finite_measurement = np.all(np.isfinite(positions_array), axis=1)
        valid_mask = (
            finite_measurement
            & np.isfinite(visibility_array)
            & (visibility_array >= self.visibility_threshold)
            & np.isfinite(depth_array)
            & (depth_array > 0.0)
        )

        for index in range(self.num_keypoints):
            # Every initialized filter advances in time
            self._predict_keypoint(index)

            # A valid measurement corrects the prediction, otherwise predict only
            if valid_mask[index]:
                R_custom = None
                if measurement_covariances is not None and np.all(np.isfinite(measurement_covariances[index])):
                    R_custom = measurement_covariances[index]
                accepted = self._update_keypoint(index, positions_array[index], R_custom)
                if not accepted:
                    valid_mask[index] = False

            # Compute the trace of the covariance matrix for diagnostics
            self.p_trace[index] = np.trace(self.P[index])

        filtered_positions, filtered_velocities = self.get_estimates()

        return filtered_positions, filtered_velocities, valid_mask

    def limit_segments(
        self, measured: np.ndarray, max_lengths: Sequence[float]
    ) -> tuple[np.ndarray, np.ndarray]:
        """Keep each predicted-only keypoint within a segment length of a measured neighbour.

        The four filters are independent: while one only predicts, its constant velocity can
        carry it away from the rest of the arm. Such a keypoint is projected back onto the
        sphere of radius ``max_lengths[k]`` (segment k joins keypoints k and k+1) around its
        measured neighbour (the proximal one first), and its velocity stretching the segment is
        removed. Returns the estimates as ``get_estimates``.

        A heuristic constraint, so P is left as it was. For the position P stays an upper
        bound: as long as the true keypoint lies inside the ball (max_lengths are
        anthropometric maxima), the projection onto that convex set never moves the estimate
        away from it. Removing the stretching velocity has no such guarantee.

        With anchor_confirmed, a tentative neighbour (just (re)initialised, possibly on an
        outlier) is no anchor: it would drag a sound keypoint onto the outlier.
        """
        anchors = np.asarray(measured, dtype=bool)
        if self.anchor_confirmed:
            anchors = anchors & self.confirmed
        for index in np.flatnonzero(self.initialized & ~np.asarray(measured, dtype=bool)):
            for neighbour in (index - 1, index + 1):
                if not 0 <= neighbour < self.num_keypoints or not anchors[neighbour]:
                    continue
                offset = self.x[index, 0:3] - self.x[neighbour, 0:3]
                length = float(np.linalg.norm(offset))
                max_length = max_lengths[min(index, neighbour)]
                if length > max_length:
                    direction = offset / length
                    self.x[index, 0:3] = self.x[neighbour, 0:3] + max_length * direction
                    stretch = np.dot(self.x[index, 3:6] - self.x[neighbour, 3:6], direction)
                    self.x[index, 3:6] -= max(0.0, stretch) * direction
                break
        return self.get_estimates()

    def get_estimates(self) -> tuple[np.ndarray, np.ndarray]:
        """Return current positions and velocities; uninitialized states are NaN."""
        positions = np.full((self.num_keypoints, 3), np.nan, dtype=float)
        velocities = np.full((self.num_keypoints, 3), np.nan, dtype=float)

        positions[self.initialized] = self.x[self.initialized, 0:3]
        velocities[self.initialized] = self.x[self.initialized, 3:6]
        return positions, velocities

    def get_diagnostics(self) -> tuple[np.ndarray, np.ndarray]:
        """Return the latest innovation vector and the trace of the covariance matrix."""
        return self.innovation.copy(), self.p_trace.copy()

    def get_consistency(self) -> tuple[np.ndarray, np.ndarray]:
        """Return the latest NIS (NaN without a measurement) and the gate-rejection flags."""
        return self.nis.copy(), self.gated.copy()

    def get_covariances(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return the position, velocity and position-velocity covariance blocks, shape (4, 3, 3).
        
        Uninitialized keypoints are NaN.
        """
        P_pp = np.full((self.num_keypoints, 3, 3), np.nan, dtype=float)
        P_vv = np.full((self.num_keypoints, 3, 3), np.nan, dtype=float)
        P_pv = np.full((self.num_keypoints, 3, 3), np.nan, dtype=float)
        P_pp[self.initialized] = self.P[self.initialized, 0:3, 0:3]
        P_vv[self.initialized] = self.P[self.initialized, 3:6, 3:6]
        P_pv[self.initialized] = self.P[self.initialized, 0:3, 3:6]
        return P_pp, P_vv, P_pv

    def reset(self, keypoint: int | str | None = None) -> None:
        """Reset one keypoint or the complete filter bank."""
        if keypoint is None:
            indices = range(self.num_keypoints)
        elif isinstance(keypoint, str):
            try:
                indices = [self.keypoint_names.index(keypoint)]
            except ValueError as exc:
                raise ValueError(f"Unknown keypoint name: {keypoint}") from exc
        else:
            index = int(keypoint)
            if index < 0 or index >= self.num_keypoints:
                raise IndexError("Keypoint index out of range.")
            indices = [index]

        for index in indices:
            self.x[index] = 0.0
            self.P[index] = 0.0
            self.initialized[index] = False
            self.update_count[index] = 0
            self.since_update[index] = np.inf