"""Hand-eye calibration of the fixed D455 with an AprilTag on the end effector (port of franka_ros2's node).

Detection: OpenCV AprilTag 36h11 + solvePnP on the colour image. Motion: random joint poses inside joint_ranges
around the start, through the joint_trajectory_controller. Sample: after settle_time, samples_per_pose detections,
outliers dropped, averaged; kept if the mean's uncertainty is under max_sem_lateral_mm / max_sem_depth_mm and the tag
tilt under max_tilt_deg. camera_extrinsics.yaml and ee_tag_extrinsics.yaml written only with a test error under
10 mm; the raw dataset is always saved (dataset:=<file> solves it again). Start with the tag in view.

As the KUKA's node (same solver, utils/handeye.py), with what the FR3 needs (11/12/2026): 7 joints, the flange fr3_link8, the topics
of the driver under /NS_1, and min_flange_z_m: the Franka Hand reaches 21 cm below the flange, so no pose nor path between two
poses brings the flange lower than that over the table (base frame, z = 0 at the base of the robot)."""

import datetime
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
import yaml
from builtin_interfaces.msg import Duration as DurationMsg
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from scipy.spatial.transform import Rotation
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from franka_thales_experiments.utils import handeye as he
from franka_thales_experiments.utils.ros_utils import (
    ControllerSwitcher,
    run_node,
    subscribe_robot_description,
)

from franka_thales_experiments.utils.robot_description import joint_names as _joint_names
JOINTS = _joint_names()   # fr3_joint1 ... fr3_joint7


def tf_to_matrix(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [t.x, t.y, t.z]
    return T


class HandEyeCalibration(Node):
    def __init__(self):
        super().__init__("handeye_calibration")
        defaults = {
            "tag_id": 0,
            "tag_size": 0.0885,               # lato del quadrato nero [m]
            "image_topic": "/camera/camera/color/image_raw",
            "camera_info_topic": "/camera/camera/color/camera_info",
            "base_frame": "base",
            "ee_frame": "fr3_link8",          # the flange of the FR3
            "num_samples": 25,
            "max_attempts": 60,
            # Half-width of the box around the start pose, per joint [rad]: the KUKA's values on the joints with the same job (base,
            # shoulder, elbow, forearm roll, wrist, flange) and 0.15 on joint 3, the upper arm roll that the KUKA does not have
            "joint_ranges": [0.30, 0.15, 0.15, 0.20, 0.60, 0.40, 0.90],
            "min_flange_z_m": 0.30,           # lowest flange height [m], see above
            # The trajectory controller commands torques (no integral): friction leaves a small error. The samples use the
            # measured joints, so it does not enter the calibration
            "move_tolerance_rad": 0.05,
            "min_joint_distance": 0.15,       # minimum distance from the previous pose [rad]
            # Minimum distance from the URDF joint limits: past them the KUKA controller stops
            # the external control with "Joint limits violated"
            "limit_margin_deg": 10.0,
            "max_speed": 0.3,                 # peak joint speed [rad/s]
            "min_move_time": 2.5,
            "settle_time": 1.0,
            "samples_per_pose": 20,           # detections averaged per sample
            "max_sem_lateral_mm": 1.0,        # maximum uncertainty of the mean, lateral
            "max_sem_depth_mm": 5.0,          # and in depth (the camera axis)
            "max_tilt_deg": 60.0,
            "dataset": "",                    # if not empty: solves this file only
            "dataset_dir": "/ros2_ws/src/experiment_logs/handeye",
            # Wait for the robot active, the camera and the TF: the launch starts them with the node, and on the
            # real robot the activation may wait for SPOC, AUT or the enabling switch in T1
            "ready_timeout": 60.0,
            "trajectory_controller": "joint_trajectory_controller",
            "velocity_controller": "rt_torque_controller",   # the follower's: stopped if active
            "joint_states_topic": "/NS_1/joint_states",
            "robot_description_topic": "/NS_1/robot_description",
            "controller_manager": "/NS_1/controller_manager",
            "trajectory_topic": "/NS_1/joint_trajectory_controller/joint_trajectory",
        }
        self.par = {n: self.declare_parameter(n, v).value for n, v in defaults.items()}

        self.bridge = CvBridge()
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)
        h = self.par["tag_size"] / 2
        self.tag_corners = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)

        self.lock = threading.Lock()
        self.K = self.D = None
        self.detections = []     # (stamp [s], T_C_T)
        self.joints = None
        self.limits = None       # (lower, upper) per JOINTS, from the URDF
        self.chain = None
        cb = ReentrantCallbackGroup()
        subscribe_robot_description(self, self.par["base_frame"], self.par["ee_frame"],
                                    self.on_chain, topic=self.par["robot_description_topic"])
        self.create_subscription(CameraInfo, self.par["camera_info_topic"], self.on_info, 1,
                                 callback_group=cb)
        self.create_subscription(Image, self.par["image_topic"], self.on_image, 2,
                                 callback_group=cb)
        self.create_subscription(JointState, self.par["joint_states_topic"], self.on_joints, 10,
                                 callback_group=cb)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            JointTrajectory, self.par["trajectory_topic"], 10)
        self.switcher = ControllerSwitcher(self, controller_manager=self.par["controller_manager"])
        # Image with the detected tag and the status, to watch with rqt_image_view
        self.overlay_pub = self.create_publisher(Image, "~/image_overlay", 2)
        self.status = "Waiting for the robot and the camera"
        self.done = False
        threading.Thread(target=self.run, daemon=True).start()

    # ── Callback ──────────────────────────────────────────────────────────

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.D = np.array(msg.d)

    def on_chain(self, chain):
        index = {n: i for i, n in enumerate(chain.joint_names)}
        if all(j in index for j in JOINTS):
            self.limits = (np.array([chain.lower[index[j]] for j in JOINTS]),
                           np.array([chain.upper[index[j]] for j in JOINTS]))
            self.chain = chain

    def _q_chain(self, q):
        """q in JOINTS order -> the chain's order."""
        idx = {n: i for i, n in enumerate(self.chain.joint_names)}
        out = np.zeros(self.chain.n_joints)
        for k, j in enumerate(JOINTS):
            out[idx[j]] = q[k]
        return out

    def _fk(self, q):
        return self.chain.forward(self._q_chain(q))

    def path_is_high(self, q0, q1):
        """The flange stays over min_flange_z_m on the whole joint-space segment q0 -> q1."""
        return all(self._fk(q0 + s * (q1 - q0))[2, 3] >= self.par["min_flange_z_m"]
                   for s in np.linspace(0.0, 1.0, 21))

    def check_start_height(self, q):
        z = self._fk(q)[2, 3]
        if z < self.par["min_flange_z_m"]:
            raise RuntimeError(f"Start pose with the flange {z:.2f} m over the base, under min_flange_z_m "
                               f"({self.par['min_flange_z_m']:.2f} m): the Franka Hand could touch the table. Raise the "
                               "robot and start again (the robot does not move)")

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.joints = np.array([pos[j] for j in JOINTS])

    def on_image(self, msg):
        if self.K is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        found = None
        for c, i in zip(corners, ids.ravel() if ids is not None else []):
            if i != self.par["tag_id"]:
                continue
            ok, rvec, tvec = cv2.solvePnP(self.tag_corners, c[0], self.K, self.D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                T = he.to_matrix(rvec.ravel(), tvec.ravel())
                found = (c, rvec, tvec, T)
                with self.lock:
                    self.detections.append((time.monotonic(), T))
                    self.detections = self.detections[-50:]
        if self.overlay_pub.get_subscription_count() > 0:
            self.publish_overlay(msg, img, found)

    def publish_overlay(self, msg, img, found):
        if found is None:
            tag_text, color = f"tag {self.par['tag_id']}: NON visibile", (0, 0, 255)
        else:
            c, rvec, tvec, T = found
            cv2.aruco.drawDetectedMarkers(img, [c], np.array([[self.par["tag_id"]]]))
            cv2.drawFrameAxes(img, self.K, self.D, rvec, tvec, self.par["tag_size"])
            tilt = np.degrees(np.arccos(abs(T[2, 2])))
            ok = tilt <= self.par["max_tilt_deg"]
            tag_text = (f"tag {self.par['tag_id']}: {np.linalg.norm(T[:3, 3]):.2f} m, "
                        f"tilted {tilt:.0f} deg" + ("" if ok else " (too much)"))
            color = (0, 200, 0) if ok else (0, 165, 255)
        for k, (text, col) in enumerate(((self.status, (255, 255, 255)), (tag_text, color))):
            y = 40 + 40 * k
            cv2.putText(img, text, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(img, text, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, "bgr8")
        out.header = msg.header
        self.overlay_pub.publish(out)

    # ── Acquisizione ──────────────────────────────────────────────────────

    def wait_stable_tag(self, timeout=5.0):
        """Robust mean of samples_per_pose new detections, or None if the tag is not seen or
        the mean is too uncertain."""
        n, start = self.par["samples_per_pose"], time.monotonic()
        recent = []
        while time.monotonic() - start < timeout and len(recent) < n:
            time.sleep(0.1)
            with self.lock:
                recent = [T for t, T in self.detections if t > start][:n]
        if len(recent) < n:
            return None
        t = np.array([T[:3, 3] for T in recent])
        med = np.median(t, axis=0)
        dev = np.abs(t - med)
        mad = np.maximum(np.median(dev, axis=0), [0.001, 0.001, 0.003])
        inliers = np.all(dev <= 3.0 * mad, axis=1)
        if inliers.sum() < 0.7 * n:
            return None
        t_in = t[inliers]
        sem = t_in.std(axis=0) / np.sqrt(len(t_in)) * 1000
        if (np.hypot(sem[0], sem[1]) > self.par["max_sem_lateral_mm"]
                or sem[2] > self.par["max_sem_depth_mm"]):
            return None
        T = np.eye(4)
        T[:3, :3] = Rotation.from_matrix(
            [R[:3, :3] for R, ok in zip(recent, inliers) if ok]).mean().as_matrix()
        T[:3, 3] = t_in.mean(axis=0)
        return T

    def ee_pose(self):
        tf = self.tf_buffer.lookup_transform(self.par["base_frame"], self.par["ee_frame"], Time(),
                                             timeout=Duration(seconds=1.0))
        return tf_to_matrix(tf)

    def move_to(self, q_target):
        delta = float(np.max(np.abs(q_target - self.joints)))
        # Start and stop at rest: the cubic profile peaks at 1.5 times the mean
        duration = max(self.par["min_move_time"], 1.5 * delta / self.par["max_speed"])
        point = JointTrajectoryPoint(positions=list(map(float, q_target)), velocities=[0.0] * len(JOINTS))
        point.time_from_start = DurationMsg(sec=int(duration),
                                            nanosec=int((duration % 1) * 1e9))
        self.pub.publish(JointTrajectory(joint_names=JOINTS, points=[point]))
        time.sleep(duration + self.par["settle_time"])
        error = float(np.max(np.abs(self.joints - q_target)))
        if error > self.par["move_tolerance_rad"]:
            raise RuntimeError(f"Motion not completed (error {error:.3f} rad): "
                               "external control stopped?")

    def wait_ready(self):
        timeout = self.par["ready_timeout"]
        self.get_logger().info(
            f"Waiting for {self.par['joint_states_topic']}, the camera and the robot TF (max {timeout:.0f} s)")
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if self.joints is not None and self.K is not None and self.limits is not None:
                try:
                    self.ee_pose()
                    return
                except tf2_ros.TransformException:
                    pass
            time.sleep(0.2)
        missing = [n for n, ok in (("joint_states", self.joints is not None),
                                   ("camera_info", self.K is not None),
                                   ("robot_description", self.limits is not None)) if not ok]
        hint = {"joint_states": f"is the robot driver started, FCI on? ({self.par['joint_states_topic']})",
                "camera_info": f"is the RealSense started? ({self.par['camera_info_topic']})",
                "robot_description": f"is the driver's robot_state_publisher started? ({self.par['robot_description_topic']})"}
        raise RuntimeError(f"Nothing arrives on {', '.join(missing) or 'the robot TF'}: "
                           + " ".join(hint[m] for m in missing))

    def acquire(self):
        self.wait_ready()
        log = self.get_logger()
        # 22/12/2026 (lab, camera already up): the node got here before the spawner had loaded the controller
        # (fr3_robot.launch.py spawns it a few seconds after the driver): retry for up to 30 s
        deadline = time.monotonic() + 30.0
        while not self.switcher.activate(self.par["trajectory_controller"], [self.par["velocity_controller"]]):
            if time.monotonic() > deadline:
                raise RuntimeError("Cannot activate the joint_trajectory_controller")
            time.sleep(1.0)
        start_q = self.joints.copy()
        self.status = "Checking the tag at the start pose"
        if self.wait_stable_tag() is None:
            self.status = "Tag not visible at the start pose: STOPPED"
            raise RuntimeError(
                f"Tag {self.par['tag_id']} not visible (or not stable) at the start pose: "
                "the robot does not move. Put the tag in view of the camera and start again.")
        log.info(f"Tag visible, start pose {np.round(start_q, 3).tolist()}. Starting.")

        # The poses' box: joint_ranges around the start, cut at the joint limits
        # minus limit_margin_deg. It stays convex and contains the start, so the segments
        # between two poses stay within the limits too
        margin = np.radians(self.par["limit_margin_deg"])
        lower, upper = self.limits[0] + margin, self.limits[1] - margin
        outside = [JOINTS[i] for i in range(len(JOINTS))
                   if not lower[i] <= start_q[i] <= upper[i]]
        if outside:
            raise RuntimeError(
                f"Start pose within {self.par['limit_margin_deg']:.0f} deg of the limit "
                f"of {', '.join(outside)}: move it away from the limit and start again (the robot does not "
                "move)")
        ranges = np.array(self.par["joint_ranges"])
        if len(ranges) != len(JOINTS):
            raise RuntimeError(f"joint_ranges needs {len(JOINTS)} values, one per joint, not {len(ranges)}")
        self.check_start_height(start_q)
        box_lo = np.maximum(start_q - ranges, lower)
        box_hi = np.minimum(start_q + ranges, upper)
        for i in range(len(JOINTS)):
            if box_hi[i] - box_lo[i] < 2 * ranges[i] - 1e-6:
                log.warn(f"{JOINTS[i]}: motion reduced to [{np.degrees(box_lo[i]):.0f}, "
                         f"{np.degrees(box_hi[i]):.0f}] deg to stay "
                         f"{self.par['limit_margin_deg']:.0f} deg from the limits")
        rng = np.random.default_rng()
        A, B, joints = [], [], []
        attempts, last_q = 0, start_q
        try:
            while len(A) < self.par["num_samples"] and attempts < self.par["max_attempts"]:
                attempts += 1
                for _ in range(200):
                    q = rng.uniform(box_lo, box_hi)
                    if (np.max(np.abs(q - last_q)) >= self.par["min_joint_distance"]
                            and self.path_is_high(last_q, q) and self.path_is_high(q, start_q)):
                        break
                else:
                    raise RuntimeError("No pose found over min_flange_z_m: start higher over the table")
                self.status = (f"Campioni {len(A)}/{self.par['num_samples']} - "
                               f"movimento {attempts}")
                self.move_to(q)
                last_q = q
                self.status = (f"Samples {len(A)}/{self.par['num_samples']} - "
                               f"reading the tag (pose {attempts})")
                T_ct = self.wait_stable_tag()
                tag = f"{len(A)}/{self.par['num_samples']} (attempt {attempts})"
                if T_ct is None:
                    log.info(f"{tag}: tag not visible or not stable, skipped")
                    continue
                tilt = np.degrees(np.arccos(abs(T_ct[2, 2])))
                if tilt > self.par["max_tilt_deg"]:
                    log.info(f"{tag}: tag tilted {tilt:.0f} deg, skipped")
                    continue
                A.append(self.ee_pose())
                B.append(T_ct)
                joints.append(self.joints.tolist())
                log.info(f"Sample {len(A)}/{self.par['num_samples']}: tag at "
                         f"{np.linalg.norm(T_ct[:3, 3]):.2f} m, tilted {tilt:.0f} deg")
        finally:
            log.info("Back to the start pose")
            self.status = f"Samples {len(A)}/{self.par['num_samples']} - back to the start"
            try:
                self.move_to(start_q)
            except RuntimeError as e:
                log.error(str(e))
        return A, B, joints

    # ── Soluzione e file ─────────────────────────────────────────────────

    def save_dataset(self, A, B, joints):
        os.makedirs(self.par["dataset_dir"], exist_ok=True)
        path = os.path.join(self.par["dataset_dir"],
                            datetime.datetime.now().strftime("handeye_%Y%m%d_%H%M%S.yaml"))
        with open(path, "w") as f:
            yaml.safe_dump({
                "tag_id": self.par["tag_id"], "tag_size": self.par["tag_size"],
                "base_frame": self.par["base_frame"], "ee_frame": self.par["ee_frame"],
                "samples": [{"T_base_ee": a.tolist(), "T_cam_tag": b.tolist(), "joints": q}
                            for a, b, q in zip(A, B, joints)],
            }, f, sort_keys=False)
        self.get_logger().info(f"Dataset salvato in {path}")

    def load_dataset(self, path):
        with open(path) as f:
            data = yaml.safe_load(f)
        return ([np.array(s["T_base_ee"]) for s in data["samples"]],
                [np.array(s["T_cam_tag"]) for s in data["samples"]])

    def write_config(self, name, data):
        """Writes the source (which goes to git) and the installed copy, if it is a separate
        file (a build without --symlink-install), so it holds at once without rebuilding."""
        from ament_index_python.packages import get_package_share_directory
        installed = os.path.join(get_package_share_directory("franka_thales_experiments"),
                                 "config", name)
        paths = {os.path.realpath(installed)}
        for src_dir in (os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..",
                                     "config"),
                        "/ros2_ws/src/franka_thales_experiments/config"):
            if os.path.isfile(os.path.join(src_dir, name)):
                paths.add(os.path.realpath(os.path.join(src_dir, name)))
        for path in sorted(paths):
            with open(path, "w") as f:
                f.write(f"# Hand-eye calibration of {datetime.date.today()} "
                        "(handeye_calibration)\n")
                yaml.safe_dump(data, f, sort_keys=False)
            self.get_logger().info(f"Written {path}")

    def solve_and_save(self, A, B):
        log = self.get_logger()
        self.status = f"Solving with {len(A)} samples"
        out = he.solve(A, B)
        s = out["diversity"]
        log.info(f"Samples: {len(A)}, used {len(out['kept'])} "
                 f"(train {out['n_train']}, test {out['n_test']}); "
                 f"rotation variety σ = {np.round(s, 2).tolist()}"
                 + ("" if s[-1] >= 0.1 else "  WARNING: rotations not varied enough"))
        log.info(f"Tag centre error: train {out['train_mm']:.1f} mm | test "
                 f"{out['test_mm']:.1f} mm (lateral {out['test_lateral_mm']:.1f}, depth "
                 f"{out['test_depth_mm']:.1f}); measured tag rotation {out['test_deg']:.1f} "
                 "deg (for information only)")
        cam = he.transform_dict(out["X"], self.par["base_frame"], "camera_color_optical_frame")
        tag = he.transform_dict(out["Y"], self.par["ee_frame"], f"tag36h11:{self.par['tag_id']}")
        log.info(f"camera ({cam['parent_frame']} → {cam['child_frame']}): "
                 f"t {cam['translation']}, q {cam['rotation']}")
        log.info(f"tag ({tag['parent_frame']} → {tag['child_frame']}): t {tag['translation']}")
        if out["acceptable"]:
            self.write_config("camera_extrinsics.yaml", cam)
            self.write_config("ee_tag_extrinsics.yaml", tag)
            log.info("Calibrazione ACCETTATA")
            self.status = f"ACCEPTED: test error {out['test_mm']:.1f} mm"
        else:
            self.status = f"NOT accepted: test error {out['test_mm']:.1f} mm"
            log.error(f"Calibration NOT accepted (threshold {he.ACCEPT_TRANSLATION_MM:.0f} mm "
                      "on the tag centre, test set): camera_extrinsics.yaml not changed")

    def run(self):
        try:
            if self.par["dataset"]:
                A, B = self.load_dataset(self.par["dataset"])
            else:
                A, B, joints = self.acquire()
                if A:
                    self.save_dataset(A, B, joints)
            if len(A) < 3:
                raise RuntimeError(f"Only {len(A)} samples: at least 3 needed (15+ better)")
            self.solve_and_save(A, B)
        except Exception as e:  # noqa: BLE001 - any error ends the calibration
            self.get_logger().error(str(e))
        finally:
            self.done = True
            # A few seconds to read the result in the camera window, then it closes
            if self.overlay_pub.get_subscription_count() > 0:
                time.sleep(5.0)
            rclpy.get_default_context().try_shutdown()


def main(args=None):
    run_node(HandEyeCalibration, args=args, multithreaded=True)


if __name__ == "__main__":
    main()
