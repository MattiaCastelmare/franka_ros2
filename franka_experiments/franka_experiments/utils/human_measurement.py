"""From a camera frame to the 3D keypoints of an arm, for human_tracker.

MediaPipe Pose (creation, re-detection) and its landmarks in pixels, then the aligned
depth: own depth of each keypoint, borrowed depth when it has none, deprojection into the
robot base frame. The robot polyline from TF is here too, as the robot geometry the
validator measures the keypoints against (or from recorded joint states, JointStateRobot)."""

import mediapipe as mp
import numpy as np
import rclpy
import math

from franka_experiments.utils.human_utils import quaternion_to_rotation
from franka_experiments.utils.logging_utils import quiet_stderr


TORSO_NAMES = ("left_shoulder", "right_shoulder", "left_hip", "right_hip")


def extract_arm_landmarks(
    pose_landmarks,
    image_shape,
    pose_side,
    keypoint_names,
):
    """Extract shoulder, elbow, wrist and index pixel coordinates."""
    if pose_landmarks is None:
        return None

    lm = mp.solutions.pose.PoseLandmark
    if pose_side == "right":
        indices = (
            lm.RIGHT_SHOULDER,
            lm.RIGHT_ELBOW,
            lm.RIGHT_WRIST,
            lm.RIGHT_INDEX,
        )
    else:
        indices = (
            lm.LEFT_SHOULDER,
            lm.LEFT_ELBOW,
            lm.LEFT_WRIST,
            lm.LEFT_INDEX,
        )

    return _pixel_landmarks(pose_landmarks, image_shape, zip(keypoint_names, indices))


def extract_torso_landmarks(pose_landmarks, image_shape):
    """Extract both shoulders and both hips (for the torso check of human_validation)."""
    if pose_landmarks is None:
        return None
    lm = mp.solutions.pose.PoseLandmark
    indices = (lm.LEFT_SHOULDER, lm.RIGHT_SHOULDER, lm.LEFT_HIP, lm.RIGHT_HIP)
    return _pixel_landmarks(pose_landmarks, image_shape, zip(TORSO_NAMES, indices))


def _pixel_landmarks(pose_landmarks, image_shape, named_indices):
    height, width = image_shape[:2]
    landmarks = {}
    for name, index in named_indices:
        point = pose_landmarks.landmark[index]
        # MediaPipe extrapolates out-of-frame landmarks: clipped to the border
        # they would read the depth of an unrelated pixel, so they are not visible
        in_frame = 0.0 <= point.x <= 1.0 and 0.0 <= point.y <= 1.0
        landmarks[name] = {
            "x_px": float(np.clip(point.x * width, 0, width - 1)),
            "y_px": float(np.clip(point.y * height, 0, height - 1)),
            "visibility": float(getattr(point, "visibility", 0.0)) if in_frame else 0.0,
        }
    return landmarks


def depth_patch_median(
    depth_image,
    u,
    v,
    radius,
    min_depth_m,
    max_depth_m,
):
    """Return the median valid depth around one image pixel."""
    height, width = depth_image.shape[:2]
    u0, u1 = max(0, u - radius), min(width, u + radius + 1)
    v0, v1 = max(0, v - radius), min(height, v + radius + 1)

    values = depth_image[v0:v1, u0:u1].astype(np.float32).ravel()
    values = values[np.isfinite(values) & (values > 0.0)]
    if values.size == 0:
        return None

    depth_m = float(np.median(values))
    if depth_image.dtype == np.uint16 or depth_m > 100.0:
        depth_m /= 1000.0

    if not min_depth_m <= depth_m <= max_depth_m:
        return None
    return depth_m


def deproject(u, v, depth_m, fx, fy, cx, cy):
    """Deproject one RGB-D pixel with the pinhole-camera model."""
    x = (u - cx) * depth_m / fx
    y = (v - cy) * depth_m / fy
    return np.array([x, y, depth_m], dtype=float)


def ray_covariance(ray_direction, sigma_perp, sigma_ray):
    """3x3 covariance with std sigma_ray along the camera ray and sigma_perp across it.

    A depth error moves a deprojected point only along its viewing ray, while
    the pixel coordinates still fix it across the ray.
    """
    r = np.asarray(ray_direction, dtype=float)
    r = r / np.linalg.norm(r)
    return sigma_perp**2 * np.eye(3) + (sigma_ray**2 - sigma_perp**2) * np.outer(r, r)


def pinhole_covariance(u, v, depth_m, intrinsics, sigma_px, sigma_depth_m):
    """3x3 covariance, in the camera frame, of the point deproject() gives for (u, v, depth).

    Independent errors of std sigma_px on u and v and sigma_depth_m on the depth, carried
    through the deprojection by its Jacobian J = d(x, y, z) / d(u, v, depth): R = J S J^T.
    The deprojection is bilinear, so this is exact but for the sigma_px * sigma_depth_m
    term of the x and y variances. A pixel error moves the point across the image at the
    same depth, a depth error along its viewing ray.
    """
    fx, fy, cx, cy = intrinsics
    J = np.array([
        [depth_m / fx, 0.0, (u - cx) / fx],
        [0.0, depth_m / fy, (v - cy) / fy],
        [0.0, 0.0, 1.0],
    ])
    return J @ np.diag([sigma_px**2, sigma_px**2, sigma_depth_m**2]) @ J.T


def depth_std(depth_m, floor_m, quad_per_m):
    """Std of a keypoint depth: a floor plus the stereo error, which grows as depth^2."""
    return float(np.hypot(floor_m, quad_per_m * depth_m**2))


def robot_polyline(tf_buffer, base_frame, links, tip_offset_m, logger):
    """The robot as a polyline in base_frame (latest TF), (K, 3); None if a TF is unknown.

    ``links`` is either a list of link names (the FR3 layout: their origins, plus the tip
    ``tip_offset_m`` along the last one's z) or the capsule list of iisy_complete.yaml
    (``robot.segments``, kuka-thales): then the polyline runs along every capsule axis in turn, p0 -> p1
    of each, because the iisy's link origins all lie in one plane while its housings are
    offset sideways by up to 0.17 m (see that file). The bridges between consecutive
    capsules run through the joints, inside the arm.
    """
    nodes = []
    poses = {}
    for item in links:
        link = item['link'] if isinstance(item, dict) else item
        if link not in poses:
            try:
                tf_msg = tf_buffer.lookup_transform(base_frame, link, rclpy.time.Time())
            except Exception as exc:
                logger.warn(f"Robot check skipped, no TF for {link}: {exc}", throttle_duration_sec=5.0)
                return None
            t, q = tf_msg.transform.translation, tf_msg.transform.rotation
            poses[link] = (quaternion_to_rotation(q.x, q.y, q.z, q.w),
                           np.array([t.x, t.y, t.z], dtype=float))
        R, t = poses[link]
        if isinstance(item, dict):
            nodes.append(t + R @ np.asarray(item['p0'], dtype=float))
            nodes.append(t + R @ np.asarray(item['p1'], dtype=float))
        else:
            nodes.append(t)
    if tip_offset_m:
        R, _ = poses[links[-1]['link'] if isinstance(links[-1], dict) else links[-1]]
        nodes.append(nodes[-1] + tip_offset_m * R[:, 2])
    return np.asarray(nodes)


class JointStateRobot:
    """The polyline of robot_polyline from joint states (forward kinematics), not TF.

    For a bag replayed in simulation: the robot in the images is the recorded one, at the
    joint angles the bag recorded, while TF holds the simulated robot. Checked against the
    simulated robot, a skeleton MediaPipe puts on the recorded one passed as a person
    (24/11/2026, end of cbf_kuka: shoulder 3-6 cm from the recorded robot's axes, 18-45 cm
    from the simulated one). The bag's stamps go back at each loop, which a TF buffer
    would reject, so the angles are kept here as received.
    """

    def __init__(self, links, tip_offset_m, max_age_s=0.5):
        import pinocchio as pin
        from franka_experiments.utils.kinematics import (
            generate_urdf_from_xacro, load_pinocchio_model)
        self.pin = pin
        self.model, self.data = load_pinocchio_model(generate_urdf_from_xacro())
        self.links = links
        self.tip_offset_m = float(tip_offset_m)
        self.max_age_s = float(max_age_s)
        self.q = pin.neutral(self.model)
        self.received_s = None

    def update(self, names, positions, now_s):
        """Store the angles of a JointState (joints unknown to the model are ignored)."""
        q = self.q.copy()   # swapped whole: the worker thread may be reading the old one
        for name, value in zip(names, positions):
            if self.model.existJointName(name):
                q[self.model.joints[self.model.getJointId(name)].idx_q] = value
        self.q = q
        self.received_s = now_s

    def polyline(self, now_s, logger):
        """(K, 3) as robot_polyline, or None without joint states received in max_age_s."""
        if self.received_s is None or now_s - self.received_s > self.max_age_s:
            logger.warn("Robot check skipped: no recent recorded joint states",
                        throttle_duration_sec=5.0)
            return None
        pin = self.pin
        pin.forwardKinematics(self.model, self.data, self.q)
        pin.updateFramePlacements(self.model, self.data)
        nodes, last_R = [], None
        for item in self.links:
            link = item['link'] if isinstance(item, dict) else item
            M = self.data.oMf[self.model.getFrameId(link)]
            last_R = M.rotation
            if isinstance(item, dict):
                nodes.append(M.translation + M.rotation @ np.asarray(item['p0'], dtype=float))
                nodes.append(M.translation + M.rotation @ np.asarray(item['p1'], dtype=float))
            else:
                nodes.append(M.translation.copy())
        if self.tip_offset_m:
            nodes.append(nodes[-1] + self.tip_offset_m * last_R[:, 2])
        return np.asarray(nodes)


def create_pose(model_complexity, min_detection_confidence, min_tracking_confidence,
                smooth_landmarks=True):
    """MediaPipe Pose in tracking mode, its graph already started.

    The graph starts on an empty frame, with the warnings TFLite prints meanwhile silenced
    (see PoseRedetector). smooth_landmarks: MediaPipe's own temporal filter of the
    landmarks, ahead of the Kalman filter (it makes their noise coloured and late).
    """
    pose = mp.solutions.pose.Pose(
        static_image_mode=False,
        model_complexity=int(np.clip(model_complexity, 0, 2)),
        smooth_landmarks=bool(smooth_landmarks),
        enable_segmentation=False,
        min_detection_confidence=float(min_detection_confidence),
        min_tracking_confidence=float(min_tracking_confidence),
    )
    with quiet_stderr():
        pose.process(np.zeros((64, 64, 3), dtype=np.uint8))
    return pose


class PoseRedetector:
    """Make MediaPipe look for a person again when the pose it tracks is not one.

    MediaPipe Pose follows one pose and runs its detector again only once that pose is
    lost; a skeleton it has latched onto a robot can hold for seconds while a real
    person walks in, unseen. Its detector alone does not fire on the robots in these
    scenes: resetting the graph (~45 ms, so at most once per cooldown_s) drops the ghost
    and finds the person as soon as one is in view.
    """

    def __init__(self, pose, after_s, cooldown_s):
        self.pose = pose
        self.after_s = float(after_s)
        self.cooldown_s = float(cooldown_s)
        self.not_a_person_since = None
        self.last_redetect = None

    def update(self, not_a_person, t, image):
        """True when the graph was reset now, after not_a_person held for after_s.

        Time going back (a bag loop) restarts both timers.
        """
        if not not_a_person:
            self.not_a_person_since = None
            return False
        if self.not_a_person_since is None or t < self.not_a_person_since:
            self.not_a_person_since = t
        cooldown_over = (self.last_redetect is None or t < self.last_redetect
                         or t - self.last_redetect >= self.cooldown_s)
        if t - self.not_a_person_since < self.after_s or not cooldown_over:
            return False
        # TFLite prints a warning each time the graph starts, from its own threads: the
        # first frame waits for the start, so both run with stderr silenced. That frame
        # (the current one) is also where the detector looks for a person again
        with quiet_stderr():
            self.pose.reset()
            self.pose.process(image)
        self.last_redetect = t
        self.not_a_person_since = None
        return True


class ArmMeasurer:
    """3D keypoints from MediaPipe landmarks and the depth frame aligned to the colour one.

    A visible keypoint without its own depth borrows the arm's (fallback_depth_std_m <= 0:
    no borrowing). The covariance a point reaches the filter with depends on
    measurement_model:
    - "isotropic": none with its own depth (the filter's default R = sigma_m^2 I); with a
      borrowed one, measurement_std across the camera ray and fallback_depth_std_m along it.
    - "pinhole": pinhole_covariance of every point, from pixel_std_px on u and v and the
      depth std: depth_std() of its own depth, fallback_depth_std_m of a borrowed one.
    Intrinsics come from set_intrinsics; until then nothing is measured.
    """

    MODELS = ("isotropic", "pinhole")

    def __init__(self, keypoint_names, visibility_threshold, patch_radius, min_depth_m,
                 max_depth_m, measurement_std, fallback_depth_std_m,
                 measurement_model="isotropic", pixel_std_px=0.0, depth_std_m=0.0,
                 depth_std_quad=0.0):
        if measurement_model not in self.MODELS:
            raise ValueError(f"measurement_model must be one of {self.MODELS}.")
        self.keypoint_names = tuple(keypoint_names)
        self.visibility_threshold = float(visibility_threshold)
        self.patch_radius = int(patch_radius)
        self.min_depth_m = float(min_depth_m)
        self.max_depth_m = float(max_depth_m)
        self.measurement_std = float(measurement_std)
        self.fallback_depth_std_m = float(fallback_depth_std_m)
        self.measurement_model = measurement_model
        self.pixel_std_px = float(pixel_std_px)
        self.depth_std_m = float(depth_std_m)
        self.depth_std_quad = float(depth_std_quad)
        self.intrinsics = None   # (fx, fy, cx, cy)
        # > 0: an index whose own depth is farther than the wrist's by more than this reads the
        # scene through a gap between the fingers (a hand spans <= 0.20 m): it takes the wrist's
        # depth, as a borrowed one. Set by human_tracker for RTMW, whose index is the fingertip:
        # +0.25 m beyond the wrist in 10 % of its frames on the bags, 2.3 % for MediaPipe's knuckle
        self.index_gap_m = 0.0

    def set_intrinsics(self, fx, fy, cx, cy):
        self.intrinsics = (float(fx), float(fy), float(cx), float(cy))

    def depth_at(self, depth, landmark):
        """Pixel (u, v) of a landmark and the median depth around it [m] (None if invalid)."""
        u, v = int(round(landmark["x_px"])), int(round(landmark["y_px"]))
        return (u, v), depth_patch_median(
            depth, u, v, self.patch_radius, self.min_depth_m, self.max_depth_m)

    def keypoint_depths(self, landmarks, visibilities, depth):
        """Pixel and own depth of each visible keypoint of one arm.

        Returns the pixels {index: (u, v)} and depths (4,) [m], 0 where the keypoint is not
        visible enough or has no valid depth around its pixel.
        """
        depths = np.zeros(len(self.keypoint_names), dtype=float)
        pixels = {}
        if landmarks is None:
            return pixels, depths
        for i, name in enumerate(self.keypoint_names):
            if visibilities[i] < self.visibility_threshold:
                continue
            pixels[i], depth_m = self.depth_at(depth, landmarks[name])
            if depth_m is not None:
                depths[i] = depth_m
        return pixels, depths

    def deproject_arm(self, pixels, own_depths, camera_tf):
        """3D keypoints of one arm in the base frame.

        Returns positions (4, 3) (NaN = not measured), the depths used (4,), the
        measurement covariances (4, 3, 3) in the base frame (NaN = the filter's default R)
        and borrowed (4,), True where a measured point has the arm's depth, not its own.
        own_depths is not modified.
        """
        positions = np.full((len(own_depths), 3), np.nan, dtype=float)
        depths = own_depths.copy()
        measurement_covs = np.full((len(own_depths), 3, 3), np.nan, dtype=float)
        borrowed_depth = np.zeros(len(own_depths), dtype=bool)
        if camera_tf is None or self.intrinsics is None:
            return positions, depths, measurement_covs, borrowed_depth

        rotation, translation = camera_tf
        # Index (3) read through a gap between the fingers: the wrist's (2) depth (index_gap_m)
        through_gap = (self.index_gap_m > 0.0 and len(own_depths) == 4 and own_depths[2] > 0.0
                       and own_depths[3] - own_depths[2] > self.index_gap_m)
        valid_depths = np.delete(own_depths, 3) if through_gap else own_depths
        valid_depths = valid_depths[valid_depths > 0.0]
        fallback_depth = None
        if self.fallback_depth_std_m > 0.0 and len(valid_depths) >= 2:
            ref_median = float(np.median(valid_depths))
            consistent = valid_depths[np.abs(valid_depths - ref_median) <= 0.20]
            if len(consistent) >= 2:
                fallback_depth = float(np.median(consistent))

        for i, (u, v) in pixels.items():
            if i == 3 and through_gap:
                borrowed, d = True, float(own_depths[2])
            else:
                borrowed = own_depths[i] <= 0.0
                d = fallback_depth if borrowed else own_depths[i]
            if d is None:
                continue

            # Deproject the 2D pixel to 3D in the camera frame and transform to the robot base frame
            point_camera = deproject(u, v, d, *self.intrinsics)
            point_base = rotation @ point_camera + translation
            if not np.all(np.isfinite(point_base)):
                continue
            positions[i] = point_base
            borrowed_depth[i] = borrowed
            if borrowed:
                depths[i] = d
            if self.measurement_model == "pinhole":
                sigma_d = (self.fallback_depth_std_m if borrowed
                           else depth_std(d, self.depth_std_m, self.depth_std_quad))
                cov_camera = pinhole_covariance(u, v, d, self.intrinsics, self.pixel_std_px, sigma_d)
                measurement_covs[i] = rotation @ cov_camera @ rotation.T
            elif borrowed:
                measurement_covs[i] = ray_covariance(
                    rotation @ point_camera, self.measurement_std, self.fallback_depth_std_m
                )
        return positions, depths, measurement_covs, borrowed_depth

    def body_points(self, body, depth, camera_tf, min_score=0.3):
        """The forecast's BODY_POINTS (7, 3) in the base frame, NaN where not seen: body = (COCO pixels (17, 2),
        RTMW scores (17,)) of the tracked person (utils/rtmw_pose.py)."""
        from franka_experiments.utils.arm_forecast import body_points_from_keypoints
        keypoints, scores = body
        points = np.full((len(keypoints), 3), np.nan)
        if camera_tf is not None and self.intrinsics is not None:
            rotation, translation = camera_tf
            for i, (u, v) in enumerate(keypoints):
                if i in range(3, 11) or scores[i] < min_score:  # ears, shoulders, arms: not body points
                    continue
                u, v = int(round(u)), int(round(v))
                depth_m = depth_patch_median(depth, u, v, self.patch_radius, self.min_depth_m, self.max_depth_m)
                if depth_m is not None:
                    points[i] = rotation @ deproject(u, v, depth_m, *self.intrinsics) + translation
        return body_points_from_keypoints(points[None], np.asarray(scores)[None], min_score)[0]

    def torso_points(self, pose_landmarks, depth, image_shape, camera_tf):
        """Shoulders (2, 3) and hips (2, 3) in the base frame, NaN where not measured."""
        points = np.full((len(TORSO_NAMES), 3), np.nan)
        landmarks = extract_torso_landmarks(pose_landmarks, image_shape)
        if landmarks is not None and camera_tf is not None and self.intrinsics is not None:
            rotation, translation = camera_tf
            for i, name in enumerate(TORSO_NAMES):
                if landmarks[name]["visibility"] < self.visibility_threshold:
                    continue
                (u, v), depth_m = self.depth_at(depth, landmarks[name])
                if depth_m is not None:
                    points[i] = rotation @ deproject(u, v, depth_m, *self.intrinsics) + translation
        return points[:2], points[2:]


class PoseGroup:
    """The pose model instances of the workers, seen by PoseRedetector as one pose.

    reset() resets every instance (each under its own lock, so never while a worker runs
    it); process() seeds the detector on the first one.
    """

    def __init__(self, poses, locks):
        self.poses, self.locks = poses, locks

    def reset(self):
        for pose, lock in zip(self.poses, self.locks):
            with lock:
                pose.reset()

    def process(self, image):
        with self.locks[0]:
            return self.poses[0].process(image)


class TimingWindow:
    """timing_log (3/12/2026): per frame, the image's age when the pair arrived, the wait for the worker, the pose
    model, the rest (depth, filters, publishing); done() returns the medians / p95 line every 5 s."""

    NAMES = ('image age at arrival', 'wait', 'pose model', 'depth wait', 'rest', 'stamp -> published')

    def __init__(self, t0):
        self.arrival, self.rows, self.t = {}, [], t0

    def arrived(self, stamp_ns, t_perf, ros_ns):
        self.arrival[stamp_ns] = (t_perf, ros_ns)

    def done(self, stamp_ns, t_start, t_infer, t_depth, t_done, now):
        arrival = self.arrival.pop(stamp_ns, None)
        for k in [k for k in self.arrival if k < stamp_ns]:
            del self.arrival[k]
        if arrival is None:
            return None
        t_arr, ros_arr = arrival
        self.rows.append(((ros_arr - stamp_ns) * 1e-6, (t_start - t_arr) * 1e3, (t_infer - t_start) * 1e3,
                          (t_depth - t_infer) * 1e3, (t_done - t_depth) * 1e3,
                          (ros_arr - stamp_ns) * 1e-6 + (t_done - t_arr) * 1e3))
        if now - self.t >= 5.0 and self.rows:
            a = np.array(self.rows)
            line = 'timing [ms] ' + ' | '.join(
                f'{n} {np.median(a[:, i]):.1f}/{np.percentile(a[:, i], 95):.1f}' for i, n in enumerate(self.NAMES)) \
                + f' (p50/p95, {len(a)} frames)'
            self.rows, self.t = [], now
            return line
        return None


# ── Landmark filter (One Euro, in stamp order) ───────────────────────────────────────────────────────────────
class OneEuroFilter:
    """Vectorised One Euro filter (Casiez et al. 2012) as MediaPipe implements it.

    The cutoff grows with the filtered speed: min_cutoff [Hz] when still (strong smoothing),
    + beta per unit of speed (value_scale units per second), so fast motion passes with
    little lag. derivate_cutoff [Hz] smooths the speed estimate.
    """

    def __init__(self, min_cutoff, beta, derivate_cutoff):
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.derivate_cutoff = float(derivate_cutoff)
        self.reset()

    def reset(self):
        self.last_raw = None
        self.filtered = None
        self.speed = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def apply(self, value, dt, value_scale=1.0):
        """Filtered value; dt [s] since the previous call (ignored on the first one)."""
        value = np.asarray(value, dtype=float)
        if self.filtered is None or dt <= 0.0:
            if self.filtered is None:
                self.filtered = value.copy()
                self.speed = np.zeros_like(value)
            self.last_raw = value.copy()
            return self.filtered.copy()
        raw_speed = (value - self.last_raw) * value_scale / dt
        self.speed = self.speed + self._alpha(self.derivate_cutoff, dt) * (raw_speed - self.speed)
        cutoff = self.min_cutoff + self.beta * np.abs(self.speed)
        tau = 1.0 / (2.0 * math.pi * cutoff)
        alpha = 1.0 / (1.0 + tau / dt)
        self.filtered = self.filtered + alpha * (value - self.filtered)
        self.last_raw = value.copy()
        return self.filtered.copy()


class LandmarkFilter:
    """MediaPipe's landmark smoothing on the merged stream of the workers.

    apply() filters a MediaPipe NormalizedLandmarkList in place (x, y, visibility), given
    the image size and the frame time. It restarts on a missing pose, a gap longer than
    reset_after_s or time going back (bag loop), and on reset() (new person detected).
    """

    def __init__(self, min_cutoff=0.05, beta=80.0, derivate_cutoff=1.0,
                 visibility_tau_s=0.3, reset_after_s=0.5):
        self.xy = OneEuroFilter(min_cutoff, beta, derivate_cutoff)
        self.visibility_tau_s = float(visibility_tau_s)
        self.reset_after_s = float(reset_after_s)
        self.reset()

    def reset(self):
        self.xy.reset()
        self.visibility = None
        self.last_time = None

    def apply(self, pose_landmarks, image_shape, time_s):
        if pose_landmarks is None:
            self.reset()
            return pose_landmarks
        landmarks = pose_landmarks.landmark
        height, width = image_shape[:2]
        xy = np.array([[lm.x * width, lm.y * height] for lm in landmarks])
        visibility = np.array([lm.visibility for lm in landmarks])

        dt = 0.0 if self.last_time is None else time_s - self.last_time
        if self.last_time is not None and not 0.0 < dt <= self.reset_after_s:
            self.reset()
            dt = 0.0
        self.last_time = time_s

        size = 0.5 * (np.ptp(xy[:, 0]) + np.ptp(xy[:, 1]))
        filtered = self.xy.apply(xy, dt, 1.0 / max(size, 1e-6))
        if self.visibility is None or dt <= 0.0:
            self.visibility = visibility
        else:
            a = 1.0 - math.exp(-dt / self.visibility_tau_s)
            self.visibility = self.visibility + a * (visibility - self.visibility)

        for lm, (u, v), vis in zip(landmarks, filtered, self.visibility):
            lm.x = float(u / width)
            lm.y = float(v / height)
            lm.visibility = float(vis)
        return pose_landmarks
