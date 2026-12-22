"""Hand-eye calibration of the D405 on the flange (camera on the robot, AprilTag fixed on the table).

T_B_E(i) X T_C_T(i) = Y, X = flange -> d405_color_optical_frame, Y = base -> tag; rewritten as X T_C_T(i) =
inv(T_B_E(i)) Y it is the fixed-camera equation (utils/handeye.solve). Poses near the start (short D405 cable):
random offset within offset_m, optical axis at the tag with aim_jitter_deg, roll within roll_deg, DLS IK; a pose
is dropped if the IK fails, a joint moves more than max_joint_delta or nears its limit, or the path leaves the
max_travel_m sphere or comes within min_tag_distance of the tag. d405_extrinsics.yaml is written only with a test
error under 10 mm; the raw dataset is always saved and can be solved again with dataset:=<file>."""

import datetime
import os
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from franka_thales_experiments.nodes.handeye_calibration import JOINTS, HandEyeCalibration
from franka_thales_experiments.utils import handeye as he
from franka_thales_experiments.utils.ros_utils import run_node
from franka_thales_experiments.utils.urdf_chain import so3_log


def _look_at(z, roll_ref):
    """Rotation with z axis = z and x axis as close as possible to roll_ref."""
    z = z / np.linalg.norm(z)
    x = roll_ref - (roll_ref @ z) * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


class HandEyeCalibrationD405(HandEyeCalibration):
    EXTRA = {
        "offset_m": 0.10,            # maximum camera displacement from the start (per sample)
        "z_bias_m": 0.0,             # the poses are moved this much up (base z)
        "max_travel_m": 0.20,        # the flange never leaves this sphere around the start
        "aim_jitter_deg": 8.0,
        "roll_deg": 25.0,            # rotation about the optical axis from the start
        "max_joint_delta": 0.6,      # [rad] from the start, per joint (short cable)
        "min_tag_distance": 0.20,    # [m] camera - tag (KUKA 0.12): the fingertips are 14 cm nearer the table than the D405
        "max_tag_distance": 0.50,
        "extrinsics_file": "d405_extrinsics.yaml",
        # 22/12/2026 (camera taped to the wrist, no Franka Hand): these joints (1-7) never move; the others are moved at
        # random within free_joint_range and a pose is kept if the tag stays within max_tag_off_axis_deg of the optical axis
        "frozen_joints": [0],        # [0] = none
        "free_joint_range": 0.25,    # [rad] around the start, per free joint
        "max_tag_off_axis_deg": 20.0,
    }

    def _par(self, name):
        if name not in self.par:
            self.par[name] = self.declare_parameter(name, self.EXTRA[name]).value
        return self.par[name]

    # ── Pose ───────────────────────────────────────────────────────────────

    def _ik(self, T_target, q0):
        idx = {n: i for i, n in enumerate(self.chain.joint_names)}
        cols = [idx[j] for j in JOINTS]
        q = q0.copy()
        for _ in range(200):
            qc = self._q_chain(q)
            T = self.chain.forward(qc)
            err = np.r_[T_target[:3, 3] - T[:3, 3], so3_log(T_target[:3, :3] @ T[:3, :3].T)]
            if np.linalg.norm(err[:3]) < 0.002 and np.linalg.norm(err[3:]) < np.radians(1.0):
                return q
            J = self.chain.jacobian(qc)[:, cols]
            q = q + J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
        return None

    def _frozen(self):
        return [int(j) - 1 for j in self._par("frozen_joints") if 1 <= int(j) <= len(JOINTS)]

    def _sample_free(self, rng, q_start, X0, tag_base, c0):
        """Joint-space sample with the frozen joints still: the tag must stay near the optical axis."""
        free = [i for i in range(len(JOINTS)) if i not in self._frozen()]
        q = q_start.copy()
        q[free] += rng.uniform(-1, 1, len(free)) * self._par("free_joint_range")
        T_C = self._fk(q) @ X0
        if np.linalg.norm(T_C[:3, 3] - c0) > self._par("offset_m"):
            return None
        p = he.invert(T_C)[:3, :3] @ tag_base + he.invert(T_C)[:3, 3]
        if p[2] <= 0 or np.degrees(np.arctan2(np.hypot(p[0], p[1]), p[2])) > self._par("max_tag_off_axis_deg"):
            return None
        if not self._par("min_tag_distance") <= np.linalg.norm(p) <= self._par("max_tag_distance"):
            return None
        return q

    def _plan(self, rng, q_start, q_now, X0, tag_base, lower, upper):
        """A valid pose (joints) or None."""
        T_E0 = self._fk(q_start)
        c0 = (T_E0 @ X0)[:3, 3]
        R_C0 = (T_E0 @ X0)[:3, :3]
        for _ in range(200):
            if self._frozen():
                q = self._sample_free(rng, q_start, X0, tag_base, c0)
                if q is None:
                    continue
            else:
                q = self._plan_ik(rng, q_start, q_now, X0, tag_base, c0, R_C0)
                if q is None:
                    continue
            if np.any(q < lower) or np.any(q > upper):
                continue
            ok = True
            for s in np.linspace(0.0, 1.0, 21):
                qs = q_now + s * (q - q_now)
                T_E = self._fk(qs)
                cam = (T_E @ X0)[:3, 3]
                if (np.linalg.norm(T_E[:3, 3] - T_E0[:3, 3]) > self._par("max_travel_m")
                        or np.linalg.norm(cam - tag_base) < self._par("min_tag_distance")):
                    ok = False
                    break
            # FR3: the fingers never under min_flange_z_m, on the way there and on the way back to the start
            ok = ok and self.path_is_high(q_now, q) and self.path_is_high(q, q_start)
            if ok and np.max(np.abs(q - q_now)) >= self.par["min_joint_distance"] / 2:
                return q
        return None

    def _plan_ik(self, rng, q_start, q_now, X0, tag_base, c0, R_C0):
        """One IK sample aimed at the tag (all the joints), or None."""
        if True:
            d = rng.normal(size=3)
            c = c0 + d / np.linalg.norm(d) * self._par("offset_m") * rng.uniform(0.3, 1.0) ** (1 / 3)
            c[2] += self._par("z_bias_m")  # poses higher than the start (base z)
            dist = np.linalg.norm(tag_base - c)
            if not self._par("min_tag_distance") <= dist <= self._par("max_tag_distance"):
                return None
            z = (tag_base - c) / dist
            jitter = Rotation.from_rotvec(rng.normal(size=3) * np.radians(self._par("aim_jitter_deg")) / np.sqrt(3))
            z = jitter.apply(z)
            roll = Rotation.from_rotvec(z * np.radians(rng.uniform(-1, 1) * self._par("roll_deg")))
            R_C = roll.as_matrix() @ _look_at(z, R_C0[:, 0])
            T_C = np.eye(4)
            T_C[:3, :3], T_C[:3, 3] = R_C, c
            q = self._ik(T_C @ he.invert(X0), q_now)
            if q is None or np.any(np.abs(q - q_start) > self._par("max_joint_delta")):
                return None
            return q

    def acquire(self):
        self.wait_ready()
        log = self.get_logger()
        if self.chain is None:
            raise RuntimeError("URDF chain not received (/robot_description)")
        deadline = time.monotonic() + 30.0   # 22/12/2026: the spawner may not have loaded it yet
        while not self.switcher.activate(self.par["trajectory_controller"], [self.par["velocity_controller"]]):
            if time.monotonic() > deadline:
                raise RuntimeError("Cannot activate the joint_trajectory_controller")
            time.sleep(1.0)
        start_q = self.joints.copy()
        self.check_start_height(start_q)
        self.status = "Checking the tag at the start pose"
        T_ct0 = self.wait_stable_tag()
        if T_ct0 is None:
            self.status = "Tag not visible at the start pose: STOPPED"
            raise RuntimeError(
                f"Tag {self.par['tag_id']} not visible (or not stable) from the D405 at the start pose: "
                "the robot does not move. Frame the tag and start again.")
        X0 = self.current_extrinsics()
        T_E0 = self.ee_pose()
        tag_base = (T_E0 @ X0 @ T_ct0)[:3, 3]
        fk_err = np.linalg.norm(self._fk(start_q)[:3, 3] - T_E0[:3, 3])
        if fk_err > 0.005:
            raise RuntimeError(f"The URDF kinematics and the TF differ by {fk_err * 1000:.0f} mm: STOPPED")
        log.info(f"Tag {np.linalg.norm(T_ct0[:3, 3]):.2f} m from the camera, "
                 f"{np.linalg.norm(tag_base[:2] - T_E0[:2, 3]):.2f} m from the flange horizontally "
                 f"(estimate with the present extrinsics). Start {np.round(start_q, 3).tolist()}. Starting.")
        margin = np.radians(self.par["limit_margin_deg"])
        lower, upper = self.limits[0] + margin, self.limits[1] - margin
        rng = np.random.default_rng()
        A, B, joints = [], [], []
        attempts, q_now = 0, start_q
        try:
            while len(A) < self.par["num_samples"] and attempts < self.par["max_attempts"]:
                attempts += 1
                q = self._plan(rng, start_q, q_now, X0, tag_base, lower, upper)
                if q is None:
                    log.warn(f"attempt {attempts}: no valid pose found, retrying")
                    continue
                self.status = f"Samples {len(A)}/{self.par['num_samples']} - motion {attempts}"
                self.move_to(q)
                q_now = self.joints.copy()
                self.status = f"Samples {len(A)}/{self.par['num_samples']} - reading the tag (pose {attempts})"
                T_ct = self.wait_stable_tag()
                tag = f"{len(A)}/{self.par['num_samples']} (tentativo {attempts})"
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
                         f"{np.linalg.norm(T_ct[:3, 3]):.2f} m, tilted {tilt:.0f} deg, flange "
                         f"{np.linalg.norm(A[-1][:3, 3] - T_E0[:3, 3]) * 100:.0f} cm from the start")
        finally:
            log.info("Back to the start pose")
            self.status = f"Samples {len(A)}/{self.par['num_samples']} - back to the start"
            try:
                self.move_to(start_q)
            except RuntimeError as e:
                log.error(str(e))
        return A, B, joints

    def current_extrinsics(self):
        """flange -> d405_color_optical_frame from the present file (CAD or the previous calibration)."""
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("franka_thales_experiments"), "config",
                            self._par("extrinsics_file"))
        with open(path) as f:
            d = yaml.safe_load(f)
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat([d["rotation"][k] for k in "xyzw"]).as_matrix()
        T[:3, 3] = [d["translation"][k] for k in "xyz"]
        return T

    # ── Soluzione e file ───────────────────────────────────────────────────

    def save_dataset(self, A, B, joints):
        os.makedirs(self.par["dataset_dir"], exist_ok=True)
        path = os.path.join(self.par["dataset_dir"],
                            datetime.datetime.now().strftime("handeye_d405_%Y%m%d_%H%M%S.yaml"))
        with open(path, "w") as f:
            yaml.safe_dump({
                "camera": "d405 (eye-in-hand)", "tag_id": self.par["tag_id"], "tag_size": self.par["tag_size"],
                "base_frame": self.par["base_frame"], "ee_frame": self.par["ee_frame"],
                "samples": [{"T_base_ee": a.tolist(), "T_cam_tag": b.tolist(), "joints": q}
                            for a, b, q in zip(A, B, joints)],
            }, f, sort_keys=False)
        self.get_logger().info(f"Dataset salvato in {path}")

    def solve_and_save(self, A, B):
        log = self.get_logger()
        self.status = f"Solving with {len(A)} samples"
        out = he.solve([he.invert(a) for a in A], B)
        s = out["diversity"]
        log.info(f"Samples: {len(A)}, used {len(out['kept'])} (train {out['n_train']}, test {out['n_test']}); "
                 f"rotation variety σ = {np.round(s, 2).tolist()}"
                 + ("" if s[-1] >= 0.1 else "  WARNING: rotations not varied enough"))
        log.info(f"Tag centre error: train {out['train_mm']:.1f} mm | test {out['test_mm']:.1f} mm "
                 f"(lateral {out['test_lateral_mm']:.1f}, depth {out['test_depth_mm']:.1f}); rotation "
                 f"of the tag {out['test_deg']:.1f} deg (for information only)")
        cam = he.transform_dict(out["X"], self.par["ee_frame"], "d405_color_optical_frame")
        tag = he.transform_dict(out["Y"], self.par["base_frame"], f"tag36h11:{self.par['tag_id']}")
        log.info(f"camera ({cam['parent_frame']} → {cam['child_frame']}): t {cam['translation']}, "
                 f"q {cam['rotation']}")
        T_E0 = A[0]
        log.info(f"tag ({tag['parent_frame']} → {tag['child_frame']}): t {tag['translation']}; "
                 f"{np.linalg.norm(out['Y'][:2, 3] - T_E0[:2, 3]) * 100:.1f} cm horizontally and "
                 f"{(T_E0[2, 3] - out['Y'][2, 3]) * 100:.1f} cm under the flange of the first sample")
        if out["acceptable"]:
            self.write_config(self._par("extrinsics_file"), cam)
            log.info("Calibrazione ACCETTATA")
            self.status = f"ACCEPTED: test error {out['test_mm']:.1f} mm"
        else:
            self.status = f"NOT accepted: test error {out['test_mm']:.1f} mm"
            log.error(f"Calibration NOT accepted (threshold {he.ACCEPT_TRANSLATION_MM:.0f} mm on the tag centre, "
                      f"test set): {self._par('extrinsics_file')} not changed")


def main(args=None):
    run_node(HandEyeCalibrationD405, args=args, multithreaded=True)


if __name__ == "__main__":
    main()
