#!/usr/bin/env python3
"""obstacle_distance: distance from each robot control point to the nearest obstacle seen by the D455 depth.

TFManager gives the link poses, MaskBuilder removes the robot (meshes + gripper) from the depth, DistanceEngine
computes the distances; /cbf/per_link_distances carries one entry per control point (the gesture's anti-collision),
/obstacle_distance/overlay_image the view. depth_callback queues frames (newest kept), a compute thread processes
them, visualize() draws from an immutable snapshot. Topics, thresholds and meshes come from robot_config_path."""
from __future__ import annotations

import os
import queue
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
import trimesh
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from franka_thales_msgs.msg import HumanRobotDistance, MultiDistance, MultiLinkDistance
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from franka_thales_experiments.utils.distance_engine import DistanceEngine
from franka_thales_experiments.utils.config import load_config_file, load_extrinsics
from franka_thales_experiments.utils.distance_utils import base_to_cam_z, compute_roi, define_control_points
from franka_thales_experiments.utils.logging_utils import ThrottledLogger
from franka_thales_experiments.utils.mask_builder import MaskBuilder
from franka_thales_experiments.utils.tool_geometry import tool_samples
from franka_thales_experiments.utils.params import declare_bool, declare_int, declare_str
from franka_thales_experiments.utils.logging_utils import PerfTimer
from franka_thales_experiments.utils.obstacle_sim import InjectedSphere
from franka_thales_experiments.utils.calibration_check import calibration_residual
from franka_thales_experiments.utils.perception_msgs import build_cp_messages
from franka_thales_experiments.utils.tf_manager import TFManager
from franka_thales_experiments.utils.visualization import VisFrame, draw_overlay


class RealTimeDistance(Node):

    def __init__(self):
        super().__init__('obstacle_distance')

        # ── Parameters ──────────────────────────────────────────────────
        # declare_str(allow_empty=False) logs at ERROR naming the parameter and
        # the received value, then raises — replacing the two bare RuntimeErrors
        # that used to be raised below without any log line.
        robot_config_path      = declare_str(self, 'robot_config_path', '')
        camera_extrinsics_path = declare_str(self, 'camera_extrinsics_path', '')
        _publish_overlay_param = declare_bool(self, 'publish_overlay_image', False)
        # publish_empty_per_link (liveness heartbeat) is declared further down,
        # once distance_cfg is loaded, so its default can come from the YAML.

        # ── Load configs ─────────────────────────────────────────────────
        self.config       = load_config_file(robot_config_path)
        self.robot_cfg    = self.config['robot']
        self.distance_cfg = self.config['distance']
        self.mask_cfg     = self.config['mask']
        self.mesh_cfg     = self.config['meshes']
        self.zones        = self.config.get('zones', {})

        self.ee_link = self.robot_cfg.get('ee_link', 'link_6')

        self.R_base, self.t_base = load_extrinsics(camera_extrinsics_path)
        self.R_base_f32 = self.R_base.astype(np.float32)
        self.t_base_f32 = self.t_base.astype(np.float32)

        # ── Flags ────────────────────────────────────────────────────────
        booleans = self.config.get('booleans', {})
        self.enable_visualization        = booleans.get('visualize', False)
        self.visual_robot_exclusion_mask = booleans.get('exclusion_mask', True)
        self.visualize_only_raw_video    = booleans.get('raw_video', False)
        self.visual_ROI                  = booleans.get('visual_ROI', False)
        self.publish_overlay_image       = (
            _publish_overlay_param
            or booleans.get('publish_overlay_image', False)
        )
        self._publish_empty_per_link     = declare_bool(
            self, 'publish_empty_per_link',
            self.distance_cfg.get('publish_empty_per_link', True))
        # Fail-closed perception (roadmap Step 7): publish the per-link topic
        # whenever anything is finite and within max_thresh, not only when
        # something sits inside [min_thresh, max_thresh]. See the long note next
        # to `publish_contact_regime` in fr3_complete.yaml.
        self._publish_contact_regime     = declare_bool(
            self, 'publish_contact_regime',
            self.distance_cfg.get('publish_contact_regime', True))

        # ── Camera intrinsics (populated by camera_info_callback) ────────
        self.bridge    = CvBridge()
        self.K         = None
        self.K_inv     = None
        self.fx = self.fy = None
        self.cx = self.cy = None
        self.cx_f32 = self.cy_f32 = None
        self.fx_inv_f32 = self.fy_inv_f32 = None

        # Frame queue 2 deep: at 90 fps the frames arrive in bursts and a 1-deep queue dropped half of them with the CPU
        # idle. frame_queue_depth:=1 = only the freshest.
        _qdepth = declare_int(self, 'frame_queue_depth', 2, minimum=1,
                              maximum=8)
        self._frame_queue      = queue.Queue(maxsize=_qdepth)
        self._last_depth_shape: Optional[tuple] = None
        self._vis_frame: Optional[VisFrame] = None
        self._vis_lock  = threading.Lock()

        # ── TF ───────────────────────────────────────────────────────────
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        critical_links = self.robot_cfg.get('critical_links', [self.ee_link])
        self.tf_mgr = TFManager(
            tf_buffer=self.tf_buffer,
            base_frame=self.robot_cfg['base_frame'],
            critical_links=critical_links,
            cache_max_age_s=float(self.distance_cfg.get('tf_cache_max_age_s', 0.5)),
            logger=self.get_logger(),
        )

        # ── Mesh loading ─────────────────────────────────────────────────
        mesh_pkg      = self.mesh_cfg.get('package', 'franka_description')
        mesh_base_dir = get_package_share_directory(mesh_pkg)
        sample_pts    = int(self.mesh_cfg.get('sample_points_per_link', 300))

        link_mesh_samples: dict[str, np.ndarray] = {}
        for link_name, rel_path in self.mesh_cfg['files'].items():
            full_path = os.path.join(mesh_base_dir, rel_path)
            link_mesh_samples[link_name] = trimesh.load(
                full_path, force='mesh').sample(sample_pts)

        # The gripper, the D405 and its bracket (meshes.tool_shapes), on the end-effector link
        # (25/11/2026, from branch dani-thesis: without them the wrist read 3.7 cm from an obstacle in 97 % of a run)
        tool = tool_samples(self.mesh_cfg)
        if tool is not None:
            link, pts = tool
            link_mesh_samples[link] = np.vstack([link_mesh_samples.get(link, np.empty((0, 3))), pts])
            self.get_logger().info(
                f'robot mask: {len(self.mesh_cfg["tool_shapes"])} tool shapes on {link} '
                f'({", ".join(s["name"] for s in self.mesh_cfg["tool_shapes"])})')

        # ── Sub-systems ──────────────────────────────────────────────────
        self.mask_builder = MaskBuilder(
            link_mesh_samples=link_mesh_samples,
            R_base=self.R_base,
            t_base=self.t_base,
            ee_link=self.ee_link,
            mask_cfg=self.mask_cfg,
            # 1 = rebuilt every frame: the skip test looks at the link origins only, a wrist rotation turned the tool under a stale mask
            skip_max=int(self.mask_cfg.get('rebuild_skip_max', 4)),
            logger=self.get_logger(),
        )
        self.distance_cfg = dict(self.distance_cfg)

        # Nominal depth rate: the EMA's fallback rate for frames without a usable interval.
        self._nominal_hz = float(self.distance_cfg.get('depth_rate_hz', 30.0))
        #: Last depth capture stamp accepted, in ns, and how many republished
        #: copies of one were dropped. DIAGNOSTIC: the count belongs in the
        #: status line because "the camera is at 90 Hz" and "the node sees
        #: 90 distinct frames" are different claims.
        self._last_depth_stamp_ns: int = 0
        self._n_dup_frames: int = 0
        # The EMA in the distance engine needs the same fallback rate for the
        # frames that carry no usable interval.
        self.distance_cfg['lpf_nominal_rate_hz'] = self._nominal_hz
        # ── Multi-obstacle rows (perception.multi_obstacle_k) ─────────────
        # The flag and the cbf_obstacle_horizon it prunes against live in the
        # CONTROL config (fr3_control.yaml), not in robot_config_path, so that
        # file is read here. Unreadable -> k = 1, i.e. today's output.
        ctrl_path = (self.declare_parameter('control_config_path', '').value
                     or os.path.join(get_package_share_directory('franka_thales_experiments'),
                                     'config', 'fr3_control.yaml'))
        try:
            with open(ctrl_path) as f:
                ctrl_cfg = yaml.safe_load(f) or {}
        except Exception as exc:
            self.get_logger().warn(
                f'control config {ctrl_path!r} not read ({exc}); multi_obstacle_k=1')
            ctrl_cfg = {}
        perc_cfg = ctrl_cfg.get('perception', {}) or {}
        # ROS parameter override (launch arg multi_obstacle_k); 0 = use the YAML.
        k_param = int(self.declare_parameter('multi_obstacle_k', 0).value)
        self.multi_k = max(1, k_param if k_param > 0
                           else int(perc_cfg.get('multi_obstacle_k', 1)))
        self.distance_cfg['multi_obstacle_k'] = self.multi_k
        self.distance_cfg['multi_obstacle_max_rows'] = int(
            perc_cfg.get('multi_obstacle_max_rows', 24))
        self.distance_cfg['multi_obstacle_horizon'] = float(
            (ctrl_cfg.get('params', {}) or {}).get('cbf_obstacle_horizon', float('inf')))
        self.distance_cfg['multi_obstacle_depth_jump_m'] = float(
            (self.config.get('tracking', {}) or {}).get('cluster_depth_jump_m', 0.10))
        # Bounded distance hold (iso_distance_hold_max_s, fr3_control.yaml params; missing = off) and the mask's depth gate,
        # both forwarded to the engine.
        self.distance_cfg['depth_gate_tol_m'] = float(
            self.mask_cfg.get('depth_gate_tol_m', 0.0))
        self.distance_cfg['depth_gate_bias_m'] = float(
            self.mask_cfg.get('depth_gate_bias_m', 0.0))
        self.get_logger().info(
            'robot mask: ' + (
                f'DEPTH-GATED, an obstacle is SEEN when it is more than '
                f'{self.distance_cfg["depth_gate_tol_m"]:.3f} m in front of '
                f'the model surface corrected by '
                f'{self.distance_cfg["depth_gate_bias_m"]:.3f} m '
                f'(mask.depth_gate_bias_m — set it to the SYSTEMATIC part of '
                f'the calibration_check residual, or the arm reads as its own '
                f'obstacle)'
                if self.distance_cfg['depth_gate_tol_m'] > 0.0 else
                '2D silhouette only — anything inside the robot outline is '
                'invisible whatever its depth (set mask.depth_gate_tol_m)'))
        self.distance_cfg['iso_distance_hold_max_s'] = float(
            (ctrl_cfg.get('params', {}) or {}).get('iso_distance_hold_max_s', 0.0))
        self.get_logger().info(
            f'distance hold bound: '
            f'{self.distance_cfg["iso_distance_hold_max_s"] * 1e3:.0f} ms '
            f'(0 = unbounded, the pre-ISO behaviour)')

        self.distance_engine = DistanceEngine(
            distance_cfg=self.distance_cfg,
            logger=self.get_logger(),
        )

        # Calibration drift check (utils/calibration_check): at most once every period_s, the projected robot model against
        # the measured depth; judged only against a recorded baseline (the absolute value carries the mesh-sampling bias).
        cal_cfg = (self.config.get('tracking', {}) or {}).get(
            'calibration_check', {}) or {}
        self._cal_enabled = bool(cal_cfg.get('enabled', True))
        self._cal_period = float(cal_cfg.get('period_s', 10.0))
        self._cal_baseline = cal_cfg.get('baseline_m')
        self._cal_tol = float(cal_cfg.get('tolerance_m', 0.03))
        self._cal_next = 0.0
        self._link_samples = link_mesh_samples

        # Simulated obstacle (utils/obstacle_sim): a sphere rendered into the depth frame to test the chain without a person.
        # Off by default, a warning at every start when on: the arm would avoid something that is not there.
        sim_cfg = self.config.get('sim_obstacle', {}) or {}
        self.sim_sphere = None
        if bool(sim_cfg.get('enabled', False)):
            self.sim_sphere = InjectedSphere(
                c0=sim_cfg.get('start_cam', [0.0, 0.0, 1.6]),
                vel=sim_cfg.get('velocity_cam', [0.0, 0.0, -0.5]),
                radius=float(sim_cfg.get('radius_m', 0.15)),
                period=float(sim_cfg.get('period_s', 2.0)),
                amplitude=float(sim_cfg.get('amplitude_m', 0.5)),
            )
            self.get_logger().warn(
                'SIMULATED OBSTACLE ENABLED — a synthetic sphere is being '
                'rendered into the depth stream. The arm will react to an '
                'object that is not there. Set sim_obstacle.enabled=false '
                'before running with a person nearby.')

        self.roi_bounds: Optional[tuple] = None

        # ── Throttled logging (period from config) ────────────────────────
        _throttle_s = float(self.distance_cfg.get('log_throttle_s', 2.0))
        self._tlog_dist   = ThrottledLogger(self.get_logger(), period_s=_throttle_s)
        self._tlog_no_obs = ThrottledLogger(self.get_logger(), period_s=_throttle_s)

        self._process_skip_count = 0
        self._vis_skip_count     = 0
        self._perf               = PerfTimer()
        # True while the per-link topic carries empty heartbeats; cleared on every
        # real publish so the DEBUG line fires per transition, never per frame.
        self._hb_active = False

        # ── Subscriptions ────────────────────────────────────────────────
        topics_cfg  = self.config.get('topics', {})
        depth_topic = topics_cfg.get('depth_image',
                                     '/camera/camera/depth/image_rect_raw')
        info_topic  = topics_cfg.get('depth_camera_info',
                                     '/camera/camera/depth/camera_info')
        self.create_subscription(Image,      depth_topic, self.depth_callback,       10)
        self.create_subscription(CameraInfo, info_topic,  self.camera_info_callback, 10)

        # ── Publishers ───────────────────────────────────────────────────
        _be_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.multi_dist_pub = self.create_publisher(
            MultiDistance,
            topics_cfg.get('multi_distance', '/human_robot/multi_distance'), 10)
        self.dist_pub = self.create_publisher(
            HumanRobotDistance,
            topics_cfg.get('distance', '/human_robot/distance'), 10)
        self.per_link_dist_pub = self.create_publisher(
            MultiLinkDistance,
            topics_cfg.get('per_link_distances', '/cbf/per_link_distances'), _be_qos)

        # ── Overlay frame id (for published overlay image header) ─────────
        self._overlay_frame_id = topics_cfg.get(
            'depth_optical_frame', 'camera_depth_optical_frame')

        self.get_logger().info(
            f'RealTimeDistance ready — '
            f'mode=control_point  '
            f'viz={self.enable_visualization}  ee_link={self.ee_link}  '
            f'sim_obstacle={self.sim_sphere is not None}')

        self._compute_thread = threading.Thread(
            target=self._compute_loop, name='rtd_compute', daemon=True)
        self._compute_thread.start()

        if self.enable_visualization or self.publish_overlay_image:
            overlay_topic = topics_cfg.get(
                'overlay_image', '/obstacle_distance/overlay_image')
            self.overlay_pub = self.create_publisher(Image, overlay_topic, 10)
            _vis_period = 1.0 / float(self.distance_cfg.get('vis_rate_hz', 10.0))
            self.create_timer(_vis_period, self.visualize)

    # ── Camera callbacks ──────────────────────────────────────────────────────

    def depth_callback(self, msg):
        # Drop duplicate frames: realsense2_camera publishes ~2/3 of the depth frames twice (same capture stamp). Same stamp
        # from one camera = same exposure, so the stamp is compared, not the content.
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns and stamp_ns == self._last_depth_stamp_ns:
            self._n_dup_frames += 1
            return
        self._last_depth_stamp_ns = stamp_ns
        # 26/11 (the user: "can the CPU hold it all?"; 1.3 cores at the D455's 60 Hz): at most max_process_hz frames a second go into the
        # pipeline (0 = all, as before); the frame-rate estimator measures the rate the pipeline really runs at, its durations follow it
        mph = float(self.distance_cfg.get('max_process_hz', 0.0))
        if mph > 0.0 and stamp_ns and stamp_ns - getattr(self, '_last_proc_ns', 0) < 1e9 / mph - 2e6:
            return
        self._last_proc_ns = stamp_ns
        try:
            _t_cvt = time.perf_counter()
            cv_image = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough')
            # Paid in the EXECUTOR's thread, once per accepted frame, whether or
            # not the compute loop ever looks at it: it is the part of the depth
            # path that competes with camera_info and TF rather than with the
            # compute.
            self._perf.set('cvt', (time.perf_counter() - _t_cvt) * 1e3)
            frame = (cv_image, msg)
            try:
                self._frame_queue.put_nowait(frame)
            except queue.Full:
                try:
                    self._frame_queue.get_nowait()
                except queue.Empty:
                    pass
                self._frame_queue.put_nowait(frame)
        except Exception as exc:
            self.get_logger().warn(f'depth_callback error: {exc}')

    def camera_info_callback(self, msg):
        if self.fx is not None:
            return
        if msg.k[0] == 0.0:
            self.get_logger().warn(
                'camera_info_callback: degenerate K (fx=0), skipping')
            return
        try:
            K     = np.array(msg.k, dtype=float).reshape(3, 3)
            K_inv = np.linalg.inv(K)
        except Exception as exc:
            self.get_logger().warn(
                f'camera_info_callback: K inversion failed ({exc}), skipping')
            return
        self.K     = K
        self.K_inv = K_inv
        self.fx = msg.k[0];  self.fy = msg.k[4]
        self.cx = msg.k[2];  self.cy = msg.k[5]
        self.fx_inv_f32 = np.float32(1.0 / self.fx)
        self.fy_inv_f32 = np.float32(1.0 / self.fy)
        self.cx_f32     = np.float32(self.cx)
        self.cy_f32     = np.float32(self.cy)
        self.mask_builder.set_intrinsics(K)
        self.get_logger().info(
            f'Camera intrinsics set: fx={self.fx:.1f}  fy={self.fy:.1f}  '
            f'cx={self.cx:.1f}  cy={self.cy:.1f}')

    # ── Compute loop ──────────────────────────────────────────────────────────

    def _compute_loop(self):
        """Background daemon thread: blocks on queue for freshest frame."""
        while rclpy.ok():
            # wait = time on an empty queue: ~0 means the compute is the limit, several ms that the frames were not delivered.
            _t_wait = time.perf_counter()
            try:
                frame = self._frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            self._perf.set('wait', (time.perf_counter() - _t_wait) * 1e3)
            try:
                if self.fx is not None:
                    # `all` is the whole per-frame cost, so the difference
                    # against tf+mask+dist+track names what the stage timers do
                    # not cover (message assembly, the vis snapshot, the
                    # obstacle-cloud export, the publishes).
                    with self._perf('all'):
                        self._process_depth_impl(frame)
            except Exception as exc:
                self._process_skip_count += 1
                self.get_logger().error(
                    f'compute error (skip #{self._process_skip_count}): {exc}',
                    throttle_duration_sec=2.0)

    def _process_depth_impl(self, frame: tuple):
        depth, depth_msg = frame
        stamp = depth_msg.header.stamp

        # Simulated obstacle FIRST, so every stage below — the exclusion mask,
        # the depth-range filter, the ROI stride, the distances, the clusters —
        # sees it exactly as it would see a real one. Copy rather than mutate:
        # the buffer belongs to cv_bridge and the visualiser reads it later.
        if self.sim_sphere is not None and self.K is not None:
            depth = depth.copy()
            self.sim_sphere.render(
                depth, stamp.sec + stamp.nanosec * 1e-9, self.K)

        # ── Depth resolution guard ────────────────────────────────────────
        if self._last_depth_shape != depth.shape:
            self._last_depth_shape = depth.shape
            self.mask_builder.invalidate()
            self.distance_engine.invalidate_grid_cache()
            self.distance_engine.reset_lpf()
            self.roi_bounds = None

        H, W   = depth.shape
        step   = int(self.distance_cfg['pixel_step'])
        margin = int(self.distance_cfg['image_margin_px'])

        # ── TF ────────────────────────────────────────────────────────────
        with self._perf('tf'):
            transforms = self.tf_mgr.lookup_all(
                self.robot_cfg['segment_links'], stamp)

        # ── Control points ────────────────────────────────────────────────
        control_points = define_control_points(
            transforms, self.robot_cfg, self.distance_cfg)
        if not control_points:
            self._publish_per_link_heartbeat(stamp)
            return

        # ── Mask + ROI ────────────────────────────────────────────────────
        with self._perf('mask'):
            self.mask_builder.rebuild(transforms, depth.shape)
            self.roi_bounds = compute_roi(
                self.mask_builder.search_exclusion_mask, H, W, margin,
                int(self.distance_cfg['roi_pad_px']))

        if self.roi_bounds is None:
            self.roi_bounds = (margin, margin, W - margin, H - margin)
        x0, y0, x1, y1 = self.roi_bounds
        # 1/12 lab: the D455 depth's left band (no right-imager overlap) and its right edge are half invalid and twice as noisy
        # (x < 80 / > 800 of 848: valid 21-78 %, noise 3 % against 1-1.5 %): the gesture's phantom obstacles were there (x 40-52)
        x0 = max(x0, int(self.distance_cfg.get('image_margin_left_px', margin)))
        x1 = min(x1, W - int(self.distance_cfg.get('image_margin_right_px', margin)))
        x, y = np.array([x0, x1]), np.array([y0, y1])

        thresholds        = self.distance_cfg['thresholds']
        fallback_distance = float(self.distance_cfg.get('fallback_distance', 2.0))

        # ── Distance — Control Points pipeline ───────────────────────────
        with self._perf('dist'):
            cp_results, n_pts = self.distance_engine.compute(
                depth=depth,
                cx_f32=self.cx_f32,
                cy_f32=self.cy_f32,
                fx_inv_f32=self.fx_inv_f32,
                fy_inv_f32=self.fy_inv_f32,
                R_base_f32=self.R_base_f32,
                t_base_f32=self.t_base_f32,
                control_points=control_points,
                x=x, y=y, step=step,
                search_exclusion_mask=self.mask_builder.search_exclusion_mask,
                transforms=transforms,
                ee_source_mask=self.mask_builder.ee_source_mask,
                dilation_margins_px=self.mask_builder.dilation_margins_px,
                frame_stamp=stamp.sec + stamp.nanosec * 1e-9,  # REAL dt for approach rate-limit
                # The robot's own depth per pixel: what is clearly in front of the arm stays an obstacle (None = 2D mask only).
                robot_depth=self.mask_builder.robot_depth,
            )
        if cp_results is None:
            self._publish_per_link_heartbeat(stamp)
            return

        self._check_calibration(depth, transforms)

        # The frame counts the tracker and the self-detection guard run on are
        # sized for a frame RATE, and this is the only place that knows what the
        # rate actually is. Before the tracking block, so a rescale lands on the
        # same frame that measured it.

        # ── Cluster + track the SAME obstacle pixels the distances used ────

        # in_band (min..max thresholds) drives the MultiDistance / fallback / log path; publishable drops the lower bound,
        # so in the contact regime (all control points under min_thresh) the safety topic still carries the rows,
        # flagged with confidence 0.5.
        in_band = [
            r for r in cp_results
            if np.isfinite(r.distance)
            and thresholds['min_thresh'] <= r.distance <= thresholds['max_thresh']
        ]
        publishable = ([r for r in cp_results
                        if np.isfinite(r.distance)
                        and r.distance <= thresholds['max_thresh']]
                       if self._publish_contact_regime else in_band)
        now = time.monotonic()
        if not publishable:
            if self._tlog_no_obs.due(now):
                self._tlog_no_obs.debug(
                    f'No near obstacle (CP mode). Fallback={fallback_distance} m')
            self._publish_fallback(fallback_distance, stamp)
            self._publish_per_link_heartbeat(stamp)
            return
        if not in_band:
            # Contact regime: nothing in the reporting band, but something
            # closer than its lower edge. The legacy fallback still goes out
            # (its consumers expect one per frame), and the per-link topic now
            # goes out too.
            self._publish_fallback(fallback_distance, stamp)
            self.get_logger().warn(
                f'CONTACT REGIME: every control point is closer than '
                f'min_thresh={thresholds["min_thresh"]:.3f} m '
                f'(nearest {min(r.distance for r in publishable):.3f} m) — '
                f'publishing per-link distances with confidence 0.5 instead of '
                f'an empty heartbeat',
                throttle_duration_sec=1.0)

        best_cp          = min(in_band or publishable, key=lambda r: r.distance)
        min_dist         = best_cp.distance
        closest_obs_pt   = best_cp.closest_obstacle_point
        closest_robot_pt = best_cp.point
        closest_uv_obs   = best_cp.closest_pixel

        closest_Z = base_to_cam_z(closest_obs_pt, self.R_base, self.t_base)

        # ── Throttled log ─────────────────────────────────────────────────
        if self._tlog_dist.due(now):
            trk = ''
            # Republished copies, cumulative. On the line because a rate read
            # off `ros2 topic hz` counts them and this node does not: the gap
            # between the two numbers is this counter.
            dup = f' dup={self._n_dup_frames}' if self._n_dup_frames else ''
            # leak = robot pixels the silhouette missed (they read as obstacles)
            # tfage = how stale the poses the mask was drawn from are, relative
            # to this depth frame. The two together say WHICH kind of mask
            # failure is happening: holes, or a mask drawn where the arm was.
            leak = f' leak={self.distance_engine.last_self_leak_px}'
            tfage = (f' tfage={self.tf_mgr.last_pose_age_s * 1e3:.0f}ms'
                     f'/L{"".join(str(n) for n in self.tf_mgr.last_levels)}')
            self._tlog_dist.info(
                f'dist={min_dist:.3f} m  Z={closest_Z:.3f} m  '
                f'pix={closest_uv_obs}  | {self._perf.summary()}{trk}'
                f'{leak}{tfage}{dup}')

        # ── Publish ───────────────────────────────────────────────────────
        self._publish_rows(cp_results, n_pts, stamp, thresholds, fallback_distance)

        # ── Visualisation snapshot ────────────────────────────────────────
        with self._vis_lock:
            self._vis_frame = VisFrame(
                depth=depth,
                robot_mask=self.mask_builder.robot_mask,
                contours=self.mask_builder.contours,
                robot_segments=[],
                cp_results=cp_results,
                closest_robot_pt=closest_robot_pt,
                closest_uv_obs=closest_uv_obs,
                min_dist=min_dist,
                roi_bounds=self.roi_bounds,
                use_segment_mode=False,
                stamp=stamp,
                visual_ROI=self.visual_ROI,
                visual_exclusion_mask=self.visual_robot_exclusion_mask,
                visualize_only_raw_video=self.visualize_only_raw_video,
            )

    def _publish_rows(self, cp_results, n_pts, stamp, thresholds, fallback_distance):
        """Build, annotate and publish MultiDistance + MultiLinkDistance."""
        want_cids = self.multi_k > 1
        msgs = build_cp_messages(
            cp_results=cp_results,
            n_pts=n_pts,
            stamp=stamp,
            frame_id=self.robot_cfg['base_frame'],
            segment_links=self.robot_cfg.get('segment_links', []),
            thresholds=thresholds,
            fallback=fallback_distance,
            zones=self.zones,
            return_cluster_ids=want_cids,
        )
        multi_msg, mld_msg = msgs[0], msgs[1]

        self.multi_dist_pub.publish(multi_msg)
        self.per_link_dist_pub.publish(mld_msg)
        self._hb_active = False   # re-arm the heartbeat transition log

    def _check_calibration(self, depth, transforms) -> None:
        """Throttled model-vs-measurement comparison. Never raises, never blocks.

        The mesh samples are transformed into base frame here rather than being
        cached, because they move with the arm — but only ``period_s`` apart, so
        the cost is a few thousand rotations every ten seconds.
        """
        if not self._cal_enabled or self.K is None:
            return
        now = time.monotonic()
        if now < self._cal_next:
            return
        self._cal_next = now + max(1.0, self._cal_period)
        try:
            base_pts = {n: (transforms[n][0] @ p.T).T + transforms[n][1]
                        for n, p in self._link_samples.items() if n in transforms}
            if not base_pts:
                return
            res = calibration_residual(
                base_pts, self.R_base, self.t_base, self.K,
                depth.astype(np.float64) * 0.001,
                min_depth=self.distance_engine.min_depth,
                max_depth=self.distance_engine.max_depth,
                gate_m=(self.distance_cfg['depth_gate_bias_m']
                        + self.distance_cfg['depth_gate_tol_m'])
                if self.distance_cfg['depth_gate_tol_m'] > 0.0 else None)
            txt = res.describe(self._cal_baseline, self._cal_tol)
            if res.is_suspicious(self._cal_baseline, self._cal_tol):
                self.get_logger().warn(txt)
            else:
                self.get_logger().info(txt)
        except Exception as exc:
            self.get_logger().error(f'calibration check skipped: {exc}',
                                    throttle_duration_sec=30.0)

    # ── Visualisation ─────────────────────────────────────────────────────────

    def visualize(self):
        try:
            self._visualize_impl()
        except Exception as exc:
            self._vis_skip_count += 1
            self.get_logger().warn(
                f'visualize error (skip #{self._vis_skip_count}): {exc}',
                throttle_duration_sec=2.0)

    def _visualize_impl(self):
        with self._vis_lock:
            frame = self._vis_frame
        if frame is None or self.K is None:
            return

        with self._perf('vis'):
            depth_vis = draw_overlay(
                frame=frame,
                zones=self.zones,
                K=self.K,
                R_base=self.R_base,
                t_base=self.t_base,
                depth_shape=frame.depth.shape,
            )

        self._publish_overlay(depth_vis, frame.stamp)
        if self.enable_visualization:
            cv2.imshow('Robot + closest distance', depth_vis)
            cv2.waitKey(1)

    def _publish_overlay(self, img: np.ndarray, stamp):
        if not self.publish_overlay_image:
            return
        try:
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            msg.header.stamp    = stamp
            msg.header.frame_id = self._overlay_frame_id
            self.overlay_pub.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'overlay publish error: {exc}')

    # ── Fallback publisher ────────────────────────────────────────────────────

    def _publish_fallback(self, distance: float, stamp):
        msg = HumanRobotDistance()
        msg.header.stamp = stamp
        msg.distance     = float(distance)
        self.dist_pub.publish(msg)

    def _publish_per_link_heartbeat(self, stamp) -> None:
        """Publish an empty MultiLinkDistance so downstream nodes can tell
        'no obstacle in range' apart from 'perception is dead'."""
        if not self._publish_empty_per_link:
            return
        if not self._hb_active:
            self._hb_active = True
            self.get_logger().debug(
                'no CP in range - publishing empty per-link heartbeat',
                throttle_duration_sec=5.0)
        msg = MultiLinkDistance()
        msg.header.stamp    = stamp
        msg.header.frame_id = self.robot_cfg['base_frame']
        msg.links           = []
        self.per_link_dist_pub.publish(msg)


def main(args=None):
    """28/11: Ctrl-C (the end of a run or of a replay) closes quietly, as the other nodes (it printed a KeyboardInterrupt traceback)."""
    rclpy.init(args=args)
    from franka_thales_experiments.utils import quiet_shutdown
    from rclpy.executors import ExternalShutdownException
    quiet_shutdown.install()
    node = RealTimeDistance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if quiet_shutdown.still_running():  # otherwise a shutdown race (context closing at the Ctrl-C)
            raise
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
