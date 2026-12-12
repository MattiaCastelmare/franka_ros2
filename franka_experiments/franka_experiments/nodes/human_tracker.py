#!/usr/bin/env python3
"""Human-arm tracking node.

RGB-D -> RTMW (GPU) or MediaPipe Pose (pose_model) -> 3D keypoints in fr3_link0 -> Kalman filter
-> current arm state and constant-velocity prediction.

Distances, controllers and visualization are intentionally kept outside this
node. The only robot geometry here is the FR3 link polyline from TF (or, for a bag replayed in the twin,
from the bag's joint states), used by the validator to reject "people" detected on the robot itself.
Pipeline, merged landmark filter, timing and body keypoints from kuka-thales (3/12/2026).
"""

import os
import threading
import time
import traceback
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseArray, Vector3
from visualization_msgs.msg import Marker

from franka_msgs.msg import HumanArmPrediction, HumanArmState, KalmanDiagnostics
from franka_experiments.utils.arm_kf import ArmKalmanFilter
from franka_experiments.utils.config import load_config_file
from franka_experiments.utils.human_measurement import LandmarkFilter
from franka_experiments.utils.human_measurement import (
    ArmMeasurer, JointStateRobot, PoseGroup, PoseRedetector, TimingWindow, create_pose, extract_arm_landmarks,
    robot_polyline,
)
from franka_experiments.utils.node_runtime import spin_quietly, teardown
from franka_experiments.utils.human_utils import (
    measurement_age, filter_step_dt, quaternion_to_rotation, build_arm_state_msg,
    build_disengaged_state_msg, build_prediction_msg, build_2d_landmarks_msg, format_topic,
    check_engagement_start, check_engagement_loss, stamp_to_ns, body_messages,
)
from franka_experiments.utils.human_validation import (
    DepthBackground, HumanValidator, landmark_regions,
)


class HumanTracker(Node):
    KEYPOINT_NAMES = ("shoulder", "elbow", "wrist", "index")

    def __init__(self):
        super().__init__("human_tracker")

        # Config
        config_path = os.path.join(
            get_package_share_directory("franka_experiments"),
            "config",
            "human_params.yaml",
        )
        config = load_config_file(config_path)["human_tracker"]
        self.base_frame = str(config["base_frame"])
        self.pose_side = str(config["pose_side"]).lower()
        if self.pose_side not in ("left", "right", "both"):
            raise ValueError("pose_side must be 'left' or 'right' or 'both'.")
        self.active_sides = ["left", "right"] if self.pose_side == "both" else [self.pose_side]

        # Inference and filtering parameters
        self.is_engaged = False
        self.first_visible_time = None
        self.first_lost_time = None
        self.engage_stability_s = float(config["engage_stability_s"])
        self.loss_stability_s = float(config["loss_stability_s"])
        self.inference_hz = max(1.0, float(config["inference_hz"]))
        # timing_log (3/12/2026): per-stage latency of the frames in the log every 5 s (TimingWindow)
        self.declare_parameter('timing_log', bool(config.get('timing_log', False)))
        self.timing_log = bool(self.get_parameter('timing_log').value)
        self.timing = TimingWindow(time.perf_counter())
        self.visibility_threshold = float(config["visibility_threshold"])
        self.max_state_age_s = float(config["max_state_age_s"])
        self.reset_after_s = max(
            self.max_state_age_s,
            float(config["reset_after_s"]),
        )
        self.max_speed_m_s = float(config["max_speed_m_s"])
        self.validator = HumanValidator(config["validation"], self.visibility_threshold)
        # A keypoint the filter only predicts stays within the segment band max of a measured neighbour
        self.segment_max_m = (
            [hi for _, hi in self.validator.bands] if bool(config["kf_limit_segments"]) else None)
        self.background = DepthBackground(
            config["validation"]["background"], float(config["min_depth_m"]))
        self.protect_px = float(config["validation"]["background"]["protect_px"])
        # FR3 links whose origins make the polyline of the robot check (fr3_link0 ... fr3_link8)
        robot_cfg = load_config_file(os.path.join(
            get_package_share_directory("franka_experiments"), "config", "fr3_complete.yaml"))
        self.robot_links = list(robot_cfg["robot"]["segment_links"])
        self.robot_tip_offset_m = float(config["validation"]["robot_tip_offset_m"])
        # Bag replayed in simulation (easy_torque human_source:=bag): the robot check runs on the
        # recorded robot, the one in the images, from the bag's joint states (JointStateRobot)
        recorded_js = str(self.declare_parameter("robot_check_joint_states", "").value)
        self.recorded_robot = None
        if recorded_js:
            self.recorded_robot = JointStateRobot(self.robot_links, self.robot_tip_offset_m)
            self.create_subscription(
                JointState, recorded_js,
                lambda msg: self.recorded_robot.update(
                    msg.name, msg.position, time.monotonic()), 50)
            self.get_logger().info(f"Robot check on the recorded robot of {recorded_js}")
        self.measurement_std = float(config["kf_measurement_std"])
        # RGB-D measurement of the keypoints (intrinsics from camera_info_cb)
        self.measurer = ArmMeasurer(
            self.KEYPOINT_NAMES, self.visibility_threshold,
            patch_radius=int(config["depth_patch_radius"]),
            min_depth_m=float(config["min_depth_m"]),
            max_depth_m=float(config["max_depth_m"]),
            measurement_std=self.measurement_std,
            fallback_depth_std_m=float(config["fallback_depth_std_m"]),
            measurement_model=str(config["kf_measurement_model"]),
            pixel_std_px=float(config["kf_pixel_std_px"]),
            depth_std_m=float(config["kf_depth_std_m"]),
            depth_std_quad=float(config["kf_depth_std_quad"]),
        )

        self.publish_prediction_enabled = bool(
            config["publish_prediction"]
        )
        self.prediction_dt = float(config["prediction_dt"])
        self.prediction_steps = int(config["prediction_steps"])

        # Camera state
        self.bridge = CvBridge()
        self.camera_frame = None
        self.last_image = None
        self.last_depth = None
        self.image_header = None
        self.current_image_time = None
        self.last_update_time = None

        # The pose model runs in its own worker thread, on the newest frame, so old camera frames never
        # accumulate. What comes after it (depth, validation, filters, publications) runs one frame at a time,
        # in stamp order, under state_lock.
        self.frame_cond = threading.Condition()
        self.pending_rgbd = None
        self.stop_event = threading.Event()
        self.state_lock = threading.Lock()
        self._last_taken_ns = None
        self._last_applied_ns = None
        self.frames_out_of_order = 0
        self.frames_without_depth = 0

        # Static camera -> robot-base transform, cached after the first lookup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.R_camera_to_base = None
        self.t_camera_to_base = None

        # merged_landmark_filter: the landmarks smoothed by one filter (utils/human_measurement.LandmarkFilter)
        self.landmark_filter = (LandmarkFilter(**config.get("landmark_filter", {}))
                                if bool(config.get("merged_landmark_filter", False)) else None)
        # Pose model: RTMW whole-body on the GPU (utils/rtmw_pose.py, the image's /opt/rtmw; its index
        # is the fingertip) or MediaPipe Pose (CPU, index on the knuckles); the pose_model ROS parameter
        # overrides the yaml. Either is made to detect again when it tracks something not a person
        self.pose_model = (str(self.declare_parameter("pose_model", "").value).strip().lower()
                           or str(config.get("pose_model", "mediapipe")).lower())
        if self.pose_model not in ("mediapipe", "rtmw"):
            raise ValueError("pose_model must be 'mediapipe' or 'rtmw'.")
        model_complexity = int(np.clip(config["model_complexity"], 0, 2))
        if self.pose_model == "rtmw":
            rtmw = dict(config.get("rtmw", {}))
            index_gap_m = float(rtmw.pop("index_gap_m", 0.25))
            try:
                from franka_experiments.utils.rtmw_pose import RtmwPose
                self.poses = [RtmwPose(**rtmw)]
            except Exception as exc:   # not in the image, no CUDA, no models
                # MediaPipe rather than no tracker: without it the person is invisible to the robot
                self.get_logger().error(f"RTMW unavailable ({exc}): falling back to MediaPipe Pose.")
                self.pose_model = "mediapipe"
            else:
                # The fingertip's depth patch reads the scene between the fingers (ArmMeasurer.index_gap_m)
                self.measurer.index_gap_m = index_gap_m
                model_info = (f"pose_model=rtmw ({self.poses[0].provider}), "
                              f"index_gap_m={self.measurer.index_gap_m:.2f}")
        if self.pose_model == "mediapipe":
            # the merged filter replaces MediaPipe's own smoothing
            smooth = bool(config["smooth_landmarks"]) and self.landmark_filter is None
            self.poses = [create_pose(model_complexity, config["min_detection_confidence"],
                                      config["min_tracking_confidence"], smooth_landmarks=smooth)]
            model_info = f"pose_model=mediapipe, model_complexity={model_complexity}"
        self.n_workers = 1
        self.pose_locks = [threading.Lock() for _ in self.poses]
        self.pose = self.poses[0]
        self.redetector = PoseRedetector(PoseGroup(self.poses, self.pose_locks),
                                         config["validation"]["redetect_after_s"],
                                         config["validation"]["redetect_cooldown_s"])

        # Kalman filter for 3D keypoints; a gated measurement still updates its bearing
        # when the filter knows where the camera rays start
        self.bearing_fallback = bool(config["kf_bearing_fallback"])
        self.kfs = {}
        self.last_valid_time = {}
        init_margin_m = float(config["kf_init_margin_m"])
        init_segment_max = ([hi for _, hi in self.validator.bands] if init_margin_m > 0.0
                            else None)

        for side in self.active_sides:
            self.kfs[side] = ArmKalmanFilter(
                dt=float(config["kf_nominal_dt"]),
                process_accel_std=np.asarray(config["kf_process_accel_std"], dtype=float),
                measurement_std=self.measurement_std,
                initial_position_std=float(config["kf_initial_position_std"]),
                initial_velocity_std=float(config["kf_initial_velocity_std"]),
                visibility_threshold=self.visibility_threshold,
                mahalanobis_threshold=float(config["kf_mahalanobis_threshold"]),
                confirm_updates=int(config["kf_confirm_updates"]),
                init_segment_max=init_segment_max,
                init_margin_m=max(0.0, init_margin_m),
                init_neighbour_age_s=float(config["kf_init_neighbour_age_s"]),
                anchor_confirmed=bool(config["kf_anchor_confirmed"]),
                bearing_position_only=bool(config["kf_bearing_position_only"]),
            )
            self.last_valid_time[side] = np.full(4, np.nan, dtype=float)

        color_topic = str(config["color_topic"])
        depth_topic = str(config["depth_topic"])
        camera_info_topic = str(config["camera_info_topic"])

        # Subscribers. pipeline (3/12/2026): the pose model starts on the colour image as it arrives and the aligned
        # depth of the same frame is joined after it, on the same worker (_matching_depth): on the robot the
        # synchronised pair waited for the aligned depth, a whole frame late in some periods (image age at arrival
        # 21 or 36 ms). The wait now overlaps the model. (A second thread for the part after the model was slower:
        # the two shared the GIL, model 7-9 -> 14 ms.) false = the synchronised pair as before.
        rgbd_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.sync_slop_ns = int(max(0.0, float(config["sync_slop_s"])) * 1e9)
        self.depth_wait_s = float(config.get("depth_wait_s", 0.04))
        self.pipeline = bool(self.declare_parameter("pipeline", bool(config.get("pipeline", True))).value)
        self.depth_cond = threading.Condition()
        self._depths = {}                  # stamp ns -> aligned depth message, the last few
        if self.pipeline:
            self.color_sub = self.create_subscription(Image, color_topic, self.color_cb, rgbd_qos)
            self.depth_sub = self.create_subscription(Image, depth_topic, self.depth_cb, rgbd_qos)
        else:
            self.color_sub = Subscriber(self, Image, color_topic, qos_profile=rgbd_qos)
            self.depth_sub = Subscriber(self, Image, depth_topic, qos_profile=rgbd_qos)
            self.rgbd_sync = ApproximateTimeSynchronizer(
                [self.color_sub, self.depth_sub],
                queue_size=max(1, int(config["sync_queue_size"])),
                slop=max(0.0, float(config["sync_slop_s"])),
            )
            self.rgbd_sync.registerCallback(self.rgbd_cb)

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            camera_info_topic,
            self.camera_info_cb,
            qos_profile_sensor_data,
        )

        # Dynamic Publishers
        latest_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        
        self.state_pubs = {}
        self.raw_state_pubs = {}
        self.prediction_pubs = {}
        self.landmarks_2d_pubs = {}
        self.kf_diag_pubs = {}

        for side in self.active_sides:
            prefix = f"{side}_" if self.pose_side == "both" else ""

            s_topic = format_topic(str(config["state_topic"]), prefix)
            rs_topic = format_topic(str(config["raw_state_topic"]), prefix)
            p_topic = format_topic(str(config["prediction_topic"]), prefix)
            l2d_topic = format_topic(str(config["landmarks_2d_topic"]), prefix)
            diag_topic = f"/human/{prefix}kf_diagnostics"

            self.state_pubs[side] = self.create_publisher(HumanArmState, s_topic, latest_qos)
            self.raw_state_pubs[side] = self.create_publisher(HumanArmState, rs_topic, latest_qos)
            self.prediction_pubs[side] = self.create_publisher(HumanArmPrediction, p_topic, latest_qos)
            self.landmarks_2d_pubs[side] = self.create_publisher(PointCloud, l2d_topic, qos_profile_sensor_data)
            self.kf_diag_pubs[side] = self.create_publisher(KalmanDiagnostics, diag_topic, latest_qos)

        # The rest of the person for the arm forecast (6/12/2026, RTMW only): head, hips, knees, ankles
        # (utils/arm_forecast.py BODY_POINTS) in the base frame, NaN where not seen, before the arm states of a frame
        self.body_pub = self.create_publisher(
            PoseArray, str(config.get("body_topic", "/human/body_keypoints")), QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        self.body_marker_pub = self.create_publisher(Marker, "/human/body_marker", 5)   # RViz: the skeleton

        self.worker_threads = [threading.Thread(
            target=self.processing_loop, args=(k,), name=f"human_tracker_worker_{k}", daemon=True)
            for k in range(self.n_workers)]
        for thread in self.worker_threads:
            thread.start()

        self.get_logger().info(
            f"HumanTracker ready: side={self.pose_side}, "
            f"base_frame={self.base_frame}, {model_info}, "
            f"inference_hz={self.inference_hz:.1f}, "
            f"landmark smoothing={'merged filter' if self.landmark_filter else 'off'}"
        )

    # ------------------------------------------------------------------
    # Camera input
    # ------------------------------------------------------------------
    def camera_info_cb(self, msg):
        if self.measurer.intrinsics is not None:
            return
        if msg.k[0] <= 0.0 or msg.k[4] <= 0.0:
            self.get_logger().warn("Invalid camera intrinsics, skipping.")
            return

        self.measurer.set_intrinsics(msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        self.camera_frame = msg.header.frame_id

        self.get_logger().info(
            "Camera intrinsics: fx={:.1f}, fy={:.1f}, cx={:.1f}, cy={:.1f}".format(
                *self.measurer.intrinsics)
        )

    def rgbd_cb(self, color_msg, depth_msg):
        """Store only the newest synchronized RGB-D pair and wake the worker."""
        if self.timing_log:
            self.timing.arrived(stamp_to_ns(color_msg), time.perf_counter(), self.get_clock().now().nanoseconds)
        with self.frame_cond:
            self.pending_rgbd = (color_msg, depth_msg)
            self.frame_cond.notify()

    def color_cb(self, color_msg):
        """pipeline: the newest colour image for the pose model (its depth is joined after the model)."""
        self.rgbd_cb(color_msg, None)

    def depth_cb(self, depth_msg):
        """pipeline: keep the last aligned depth images by stamp (_matching_depth)."""
        stamp = stamp_to_ns(depth_msg)
        with self.depth_cond:
            # Time went back (a looped bag): the old images match nothing any more. The oldest ARRIVAL is dropped,
            # not the smallest stamp: after a loop every new image had the smallest stamp, was dropped at once and
            # no frame found its depth again (12/12/2026, the voice in simulation lost the person after 151 s).
            if self._depths and stamp < max(self._depths) - 10 * self.sync_slop_ns - 1_000_000_000:
                self._depths.clear()
            self._depths[stamp] = depth_msg
            while len(self._depths) > 8:
                del self._depths[next(iter(self._depths))]
            self.depth_cond.notify_all()

    def _matching_depth(self, stamp_ns):
        """The aligned depth of the frame stamped stamp_ns (within sync_slop_s), waiting up to depth_wait_s for it;
        None if it does not come (the frame is dropped)."""
        deadline = time.monotonic() + self.depth_wait_s

        def find():
            best = min(self._depths, key=lambda k: abs(k - stamp_ns), default=None)
            return best if best is not None and abs(best - stamp_ns) <= self.sync_slop_ns else None
        with self.depth_cond:
            while True:
                key = find()
                if key is not None:
                    return self._depths[key]
                left = deadline - time.monotonic()
                if left <= 0.0 or self.stop_event.is_set():
                    return None
                self.depth_cond.wait(timeout=left)

    def processing_loop(self, worker=0):
        """Process each new pair as soon as it arrives, at most inference_hz.

        The cap works on the image stamps: a frame closer than ~one period to
        the last one taken is skipped, never delayed, so it adds no latency.
        Each worker takes the newest pending pair when it is free.
        """
        min_spacing_ns = int(0.9e9 / self.inference_hz)  # 10% tolerance on stamp jitter

        while not self.stop_event.is_set():
            with self.frame_cond:
                # The timeout only lets a shutdown be noticed while no frame arrives
                if not self.frame_cond.wait_for(lambda: self.pending_rgbd is not None,
                                                timeout=0.1):
                    continue
                rgbd = self.pending_rgbd
                self.pending_rgbd = None
                stamp_ns = stamp_to_ns(rgbd[0])
                if (self._last_taken_ns is not None
                        and 0 <= stamp_ns - self._last_taken_ns < min_spacing_ns):
                    continue
                self._last_taken_ns = stamp_ns

            try:
                self.process_rgbd(*rgbd, worker=worker)
            except Exception:
                if not rclpy.ok():
                    break
                # Keep the worker alive: a dead thread would silently stop every publication
                self.get_logger().error(
                    f"Frame processing failed:\n{traceback.format_exc()}",
                    throttle_duration_sec=2.0,
                )

    def process_rgbd(self, color_msg, depth_msg, worker=0):
        """Convert and process one synchronized RGB-D pair (MediaPipe on the worker's instance).

        A pair that finishes after a newer one was applied is dropped (time going back by more
        than reset_after_s is a bag loop and is applied: the filters restart on it).
        """
        try:
            # MediaPipe wants RGB, which is also the RealSense encoding: no conversion
            image = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding="rgb8")
            depth = (None if depth_msg is None
                     else self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough"))
        except Exception as exc:
            self.get_logger().warn(
                f"Image conversion failed: {exc}", throttle_duration_sec=2.0)
            return

        # Aligned depth must have exactly the same image size as RGB
        if depth is not None and image.shape[:2] != depth.shape[:2]:
            self.get_logger().error(
                f"RGB and aligned depth have different resolutions: "
                f"RGB={image.shape[1]}x{image.shape[0]}, "
                f"depth={depth.shape[1]}x{depth.shape[0]}",
                throttle_duration_sec=2.0,
            )
            return
        if self.measurer.intrinsics is None:
            return

        t_start = time.perf_counter()
        with self.pose_locks[worker]:
            result = self.poses[worker].process(image)
        t_infer = time.perf_counter()
        t_depth = t_infer
        if depth is None:            # pipeline: the frame's aligned depth, now that the model is done
            depth_msg = self._matching_depth(stamp_to_ns(color_msg))
            t_depth = time.perf_counter()
            if depth_msg is None:
                self.frames_without_depth += 1
                return
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            if image.shape[:2] != depth.shape[:2]:
                self.get_logger().error(
                    f"RGB and aligned depth have different resolutions: RGB={image.shape[1]}x{image.shape[0]}, "
                    f"depth={depth.shape[1]}x{depth.shape[0]}", throttle_duration_sec=2.0)
                return
        self.apply_frame(color_msg, image, depth, result, t_start, t_infer, t_depth)

    def apply_frame(self, color_msg, image, depth, result, t_start, t_infer, t_depth):
        """Depth, validation, filters and publications of one frame, in stamp order."""
        stamp_ns = stamp_to_ns(color_msg)
        with self.state_lock:
            back_ns = (self._last_applied_ns - stamp_ns
                       if self._last_applied_ns is not None else -1)
            if 0 <= back_ns < int(self.reset_after_s * 1e9):
                self.frames_out_of_order += 1
                return
            self._last_applied_ns = stamp_ns
            self.last_image = image
            self.last_depth = depth
            self.image_header = color_msg.header
            self.current_image_time = rclpy.time.Time.from_msg(color_msg.header.stamp)
            self.update_state(result)
        if self.timing_log:
            line = self.timing.done(stamp_ns, t_start, t_infer, t_depth, time.perf_counter(), time.perf_counter())
            if line:
                self.get_logger().info(line)

    # ------------------------------------------------------------------
    # Static TF
    # ------------------------------------------------------------------
    def get_camera_to_base_transform(self):
        if self.R_camera_to_base is not None:
            return self.R_camera_to_base, self.t_camera_to_base
        if self.camera_frame is None:
            return None

        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.camera_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except Exception as exc:
            self.get_logger().warn(
                f"Camera-to-base TF unavailable: {exc}",
                throttle_duration_sec=2.0,
            )
            return None

        q = tf_msg.transform.rotation
        self.R_camera_to_base = quaternion_to_rotation(
            q.x, q.y, q.z, q.w
        )
        self.t_camera_to_base = np.array(
            [
                tf_msg.transform.translation.x,
                tf_msg.transform.translation.y,
                tf_msg.transform.translation.z,
            ],
            dtype=float,
        )
        self.get_logger().info(
            f"Cached TF: {self.camera_frame} -> {self.base_frame}"
        )
        return self.R_camera_to_base, self.t_camera_to_base

    def compute_dt(self, current_time):
        dt, restart = filter_step_dt(self.last_update_time, current_time,
                                     list(self.kfs.values())[0].dt, self.reset_after_s)
        if restart:
            for side in self.active_sides:
                self.kfs[side].reset()
                self.last_valid_time[side][:] = np.nan
        return dt


    # ------------------------------------------------------------------
    # Kalman update and publications
    # ------------------------------------------------------------------
    def update_state(self, result=None):
        if self.measurer.intrinsics is None:
            return

        # MediaPipe pose estimation on the latest RGB image (done by the worker), 2D keypoints
        if result is None:
            with self.pose_locks[0]:
                result = self.pose.process(self.last_image)

        # Compute current time for dt and engage logic
        current_time = self.current_image_time.nanoseconds * 1e-9
        if self.landmark_filter is not None:
            self.landmark_filter.apply(result.pose_landmarks, self.last_image.shape, current_time)

        # Landmarks and Visibility
        current_visibilities = {}
        extracted_landmarks = {}

        for side in self.active_sides:
            landmarks = extract_arm_landmarks(
                result.pose_landmarks, self.last_image.shape, side, self.KEYPOINT_NAMES
            )
            extracted_landmarks[side] = landmarks
            
            vis = np.zeros(4, dtype=float)
            if landmarks is not None:
                for i, name in enumerate(self.KEYPOINT_NAMES):
                    vis[i] = landmarks[name]["visibility"]
            current_visibilities[side] = vis

            # Published for every processed frame (also when not engaged)
            self.landmarks_2d_pubs[side].publish(
                build_2d_landmarks_msg(landmarks, self.KEYPOINT_NAMES, self.image_header)
            )

        # 3D measurement and validation run on every frame: tracking starts only on an arm
        # that is already measured in 3D and passes the identity checks (human_validation)
        camera_tf = self.get_camera_to_base_transform()
        if getattr(result, "body", None) is not None and camera_tf is not None:
            body, skeleton = body_messages(self.measurer.body_points(result.body, self.last_depth, camera_tf),
                                           self.image_header, self.base_frame)
            self.body_pub.publish(body)
            self.body_marker_pub.publish(skeleton)
        if self.validator.check_background:
            # The tracked person is never absorbed into the static scene
            protect = (landmark_regions(extracted_landmarks.values(), self.protect_px)
                       if self.is_engaged else ())
            self.background.update(self.last_depth, current_time, protect)
        if not self.validator.check_robot:
            robot_nodes = None
        elif self.recorded_robot is not None:
            robot_nodes = self.recorded_robot.polyline(time.monotonic(), self.get_logger())
        else:
            robot_nodes = robot_polyline(self.tf_buffer, self.base_frame, self.robot_links,
                                         self.robot_tip_offset_m, self.get_logger())
        measurements = {}
        for side in self.active_sides:
            pixels, own_depths = self.measurer.keypoint_depths(
                extracted_landmarks[side], current_visibilities[side], self.last_depth)
            positions, depths, measurement_covs, borrowed = self.measurer.deproject_arm(
                pixels, own_depths, camera_tf)
            # Own depth (a borrowed one is the rest of the arm's, no evidence of this keypoint)
            direct = ~borrowed
            foreground = [
                self.background.foreground(*pixels[i], depths[i])
                if direct[i] and i in pixels and depths[i] > 0.0 else None
                for i in range(4)
            ]
            # A keypoint reading the robot or the scene in front of the arm is placed again,
            # with a depth borrowed from the rest of the arm (rare: only then deproject twice)
            occluded = self.validator.occluded(positions, depths, direct, foreground, robot_nodes)
            if occluded:
                own_depths[occluded] = 0.0
                positions, depths, measurement_covs, borrowed = self.measurer.deproject_arm(
                    pixels, own_depths, camera_tf)
                direct = ~borrowed
                for i in occluded:
                    foreground[i] = None
            # Rejected keypoints become NaN: the filter only predicts them this frame
            accepted = self.validator.filter_arm(
                side, positions, direct, foreground, robot_nodes, learn=self.is_engaged,
                t=current_time)
            measurements[side] = (positions, accepted, depths, measurement_covs, direct)
        rejects = self.validator.report(current_time)
        if rejects:
            self.get_logger().info(
                f"Validation rejects in the last 5 s: {rejects} "
                f"(since start: {self.validator.summary()})")
        reason = self.validator.not_a_person(self.active_sides)
        if self.redetector.update(reason is not None, current_time, self.last_image):
            if self.landmark_filter is not None:
                self.landmark_filter.reset()
            self.get_logger().info(
                f"Pose re-detection (rtmw): the tracked pose is not a person ({reason})",
                throttle_duration_sec=5.0)

        # Engage Logic: on one arm, higher visibility, shoulder and elbow measured in 3D and
        # accepted by the validator, and a plausible torso; all of it for engage_stability_s
        if not self.is_engaged:
            candidate = any(
                check_engagement_start([side], self.validator.engage_visibility_threshold,
                                       current_visibilities)
                and self.validator.engageable(measurements[side][1], measurements[side][4])
                for side in self.active_sides
            )
            # The torso is measured only when its check is on
            if candidate and (not self.validator.check_torso or self.validator.torso_ok(
                    *self.measurer.torso_points(result.pose_landmarks, self.last_depth,
                                                self.last_image.shape, camera_tf))):
                if self.first_visible_time is None:
                    self.first_visible_time = current_time
                elif (current_time - self.first_visible_time) >= self.engage_stability_s:
                    self.is_engaged = True
                    self.first_visible_time = None
                    self.get_logger().info(
                        "Human ENGAGED: at least one arm is stably measured. Start tracking.",
                        throttle_duration_sec=1.0
                    )
            else:
                self.first_visible_time = None

            if not self.is_engaged:
                for side in self.active_sides:
                    self.state_pubs[side].publish(build_disengaged_state_msg(
                        current_visibilities[side], self.image_header, self.base_frame))
                return

        # Compute the time delta since the last update
        dt = self.compute_dt(current_time)

        speed_logs = []
        current_validities = {}

        # Iterate on each active side (left/right) and process the keypoints
        for side in self.active_sides:
            visibilities = current_visibilities[side]
            positions, accepted, depths, measurement_covs, _ = measurements[side]
            log_prefix = f"[{side.upper()}] " if len(self.active_sides) > 1 else ""

            # Publish raw data for KF post-comparison
            raw_msg = build_arm_state_msg(
                positions=positions, velocities=np.zeros((4, 3)), visibilities=visibilities, 
                measured=np.ones(4, dtype=bool), keypoint_valid=np.ones(4, dtype=bool), 
                age=np.zeros(4), header=self.image_header, base_frame=self.base_frame
            )
            self.raw_state_pubs[side].publish(raw_msg)

            # --- Kalman Filter Update ---
            filtered_pos, filtered_vel, measured = self.kfs[side].step(
                positions=accepted, visibilities=visibilities, depths=depths, dt=dt,
                measurement_covariances=measurement_covs,
                ray_origin=camera_tf[1] if self.bearing_fallback and camera_tf is not None else None,
            )
            if self.segment_max_m is not None:
                filtered_pos, filtered_vel = self.kfs[side].limit_segments(
                    measured, self.segment_max_m)

            # Update the last valid time for each keypoint
            self.last_valid_time[side][measured] = current_time
            age = measurement_age(self.last_valid_time[side], current_time)

            # Reset any keypoint whose latest valid measurement is too old
            for i in range(4):
                if self.kfs[side].initialized[i] and age[i] > self.reset_after_s:
                    self.kfs[side].reset(i)
                    self.last_valid_time[side][i] = np.nan
                    filtered_pos[i] = np.nan
                    filtered_vel[i] = np.nan
                    age[i] = -1.0

            # Determine which keypoints are valid for publication: a tentative keypoint (fewer
            # than kf_confirm_updates measurements since its start) is still filtered, not published
            keypoint_valid = (
                self.kfs[side].confirmed & np.all(np.isfinite(filtered_pos), axis=1)
                & (age >= 0.0) & (age <= self.max_state_age_s)
            )
            
            # Save validity for the disengage logic
            current_validities[side] = keypoint_valid

            # Publish KF Diagnostics
            innovations, p_traces = self.kfs[side].get_diagnostics()
            nis, gated = self.kfs[side].get_consistency()
            diag_msg = KalmanDiagnostics()
            diag_msg.header = self.image_header
            for i in range(4):
                vec = Vector3()
                vec.x, vec.y, vec.z = float(innovations[i, 0]), float(innovations[i, 1]), float(innovations[i, 2])
                diag_msg.innovations.append(vec)
                diag_msg.p_traces.append(float(p_traces[i]))
                diag_msg.nis.append(float(nis[i]))
                diag_msg.gated.append(bool(gated[i]))
            self.kf_diag_pubs[side].publish(diag_msg)

            # Sanity Check: discard any keypoint whose speed exceeds a reasonable threshold
            speed = np.linalg.norm(filtered_vel, axis=1)
            for i in range(4):
                if keypoint_valid[i] and speed[i] > self.max_speed_m_s:
                    self.get_logger().warn(
                        f"{log_prefix}Anomalous velocity for {self.KEYPOINT_NAMES[i]}: {speed[i]:.2f} m/s. Discard data.",
                        throttle_duration_sec=1.0,
                    )
                    keypoint_valid[i] = False
                    self.kfs[side].reset(i)

            # Publish Filtered State
            state_msg = build_arm_state_msg(
                positions=filtered_pos, velocities=filtered_vel, visibilities=visibilities, measured=measured,
                keypoint_valid=keypoint_valid, age=age, header=self.image_header, base_frame=self.base_frame,
                covariances=self.kfs[side].get_covariances(), frames_seen=self.kfs[side].update_count,
            )
            self.state_pubs[side].publish(state_msg)

            # Publish Constant-Velocity Prediction if enabled
            if self.publish_prediction_enabled:
                pred_msg = build_prediction_msg(
                    filtered_pos, filtered_vel, keypoint_valid, age, self.prediction_dt, 
                    self.prediction_steps, self.image_header, self.base_frame
                )
                self.prediction_pubs[side].publish(pred_msg)

            # Log the KF speed for each keypoint
            values = [speed[i] if keypoint_valid[i] else np.nan for i in range(4)]
            speed_logs.append(
                f"{log_prefix}SH={values[0]:.3f}, EL={values[1]:.3f}, "
                f"WR={values[2]:.3f}, HA={values[3]:.3f}"
            )

        self.last_update_time = current_time

        if speed_logs:
            self.get_logger().info(
                " | ".join(speed_logs),
                throttle_duration_sec=1.0,
            )

        # Disengage Logic
        if self.is_engaged:
            if check_engagement_loss(self.active_sides, current_validities):
                if self.first_lost_time is None:
                    self.first_lost_time = current_time
                elif (current_time - self.first_lost_time) >= self.loss_stability_s:
                    self.is_engaged = False
                    self.first_lost_time = None
                    self.get_logger().warn(
                        "Human LOST: all keypoints are occluded or expired. DISENGAGE.", 
                        throttle_duration_sec=1.0
                    )
                    
                    # Total reset of filters
                    for side in self.active_sides:
                        self.kfs[side].reset()
                        self.last_valid_time[side][:] = np.nan
                    self.validator.reset()
            else:
                self.first_lost_time = None

    def stop_worker(self):
        self.stop_event.set()
        with self.frame_cond:
            self.frame_cond.notify_all()
        with self.depth_cond:
            self.depth_cond.notify_all()
        # The worker notices the stop within 0.1 s, or after the frame it is processing (bounded at shutdown)
        for thread in self.worker_threads:
            thread.join(timeout=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = HumanTracker()
    try:
        spin_quietly(node)
    finally:
        teardown(node, before=lambda: (node.stop_worker(), [pose.close() for pose in node.poses]))


if __name__ == "__main__":
    main()
