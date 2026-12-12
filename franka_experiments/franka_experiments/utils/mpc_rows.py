"""The rows and terms the MPC (mpc_commander) puts in its QP each build, from what it perceives: the depth obstacles
and the known spheres (MpcObstacles), the tracked arms and their forecast (MpcHumans), the task terms, the
robot's own rows; the task preview sampled on the plan's grid and the summary lines (numpy, no ROS but the
message types it reads)."""

from collections import deque

import numpy as np
from rclpy.time import Time
from scipy.spatial.transform import Rotation, Slerp

from franka_experiments.utils.capsule_geometry import CAPSULE_KEYPOINTS, points_to_capsules
from franka_experiments.utils.constants import NUM_JOINTS
from franka_experiments.utils.arm_forecast import FRAME_DT, sigma_along_horizon
from franka_experiments.utils.human_utils import ee_trajectory_arrays, extract_human_covariances, extract_human_keypoints
from franka_experiments.utils.kinematics import so3_log

MAX_IMAGE_LATENCY_S = 0.5   # an arm state stamped further back is a replayed bag: use its receipt time
D_TARGET = np.vstack((np.eye(3), np.zeros((3, 3))))   # ∂r/∂target of the TCP tracking term (rows v, then ω)


class MpcObstacles:
    """The obstacles of the distance rows other than the tracked arms: known fixed spheres (static_spheres), the moving
    one of sphere_distance (sphere_topic), and the depth obstacles of real_time_distance (depth_topic)."""

    def __init__(self, cfg, param):
        self.table_height = cfg.table_height
        self.d_activate = float(param('d_activate'))
        # Known fixed spheres [x, y, z, r, ...] (easy_torque sim_sphere): distance rows like the arm's, exact
        # geometry, no forecast and no margin
        spheres = np.asarray(param('static_spheres'), dtype=float)
        if spheres.size % 4:
            raise ValueError('static_spheres must be [x, y, z, r] per sphere')
        spheres = spheres.reshape(-1, 4)
        spheres = spheres[spheres[:, 3] > 0.0]   # r <= 0: none
        self.spheres = (spheres, np.zeros((len(spheres), 3)))   # ([x, y, z, r], [vx, vy, vz]) per sphere, swapped whole
        self.sphere_received = None   # when the moving sphere's state arrived (its prediction counts from there)
        self.sphere_age_max_s = 0.2   # cap on that age: a stalled publisher is not extrapolated for ever
        # sphere_topic (sphere_distance's state [x, y, z, r, vx, vy, vz]): the sphere moves, it replaces them;
        # sphere_prediction: node k sees it at c + v·k·dt, else at c
        self.sphere_prediction = bool(param('sphere_prediction'))
        # Depth obstacles (16/11/2026): real_time_distance's closest obstacle point per robot control point
        # (/cbf/per_link_distances), each a point obstacle at rest in the distance rows, as the spheres. The MPC
        # alone then sees what the CBF sees, not only the tracked arms. Points at the table's height are left to
        # the table and workspace rows. '' = off
        self.depth_max_age_s = float(param('depth_max_age_s'))
        self.depth_points_max = int(param('depth_points_max'))
        self.depth_table_band = float(param('depth_table_band'))
        self.depth_match_cbf = bool(param('depth_match_cbf'))
        self.depth_inflation_max = float(param('depth_inflation_max'))
        # The obstacle's tracked velocity (real_time_distance's obstacle_velocity), as the arms' forecast: node k
        # sees the point at o + v·min(age + k·dt, prediction_cap_s), v = 0 below velocity_deadband
        self.depth_velocity = bool(param('depth_velocity'))
        self.depth_cap_s = float(param('prediction_cap_s'))
        self.depth_deadband = float(param('velocity_deadband'))
        # A young track's velocity is noise (obstacle_velocity_max 2 m/s over prediction_cap_s = 0.6 m of shift):
        # used only from as many frames as the CBF waits for (the CBF config's obstacle_velocity_min_frames)
        self.depth_min_frames = int(param('depth_velocity_min_frames'))
        self.latest_depth = None   # (msg, receipt time)

    def sphere_state(self, data, now):
        """sphere_distance's [x, y, z, r, vx, vy, vz]: the sphere, from now."""
        data = np.asarray(data, dtype=float)
        if data.size == 7 and data[3] > 0.0:
            self.spheres = (data[None, :4].copy(), data[None, 4:].copy())
            self.sphere_received = now

    def sphere_age(self, now) -> float:
        """How old the moving sphere's state is now (0 without one), capped at sphere_age_max_s."""
        return (min(max((now - self.sphere_received).nanoseconds * 1e-9, 0.0), self.sphere_age_max_s)
                if self.sphere_received is not None else 0.0)

    def depth_points(self, now) -> np.ndarray:
        """(n, 11) from the latest depth message, if fresh: per obstacle, its point (3), the robot control point
        that saw it (3, centre), the distance the CBF uses (1, with real_time_distance's blind band already
        taken off), its tracked velocity (3) and the message's age (1). Valid, within d_activate + 0.2 m, without
        the ones at the table's height, merged within 1 cm (the closest kept), at most depth_points_max."""
        if self.latest_depth is None:
            return np.zeros((0, 11))
        msg, received = self.latest_depth
        age = (now - received).nanoseconds * 1e-9
        if age > self.depth_max_age_s:
            return np.zeros((0, 11))
        floor = self.table_height + self.depth_table_band
        found = sorted((link.distance, (link.closest_point_human.x, link.closest_point_human.y,
                                        link.closest_point_human.z),
                        (link.closest_point_robot.x, link.closest_point_robot.y, link.closest_point_robot.z),
                        (link.obstacle_velocity.x, link.obstacle_velocity.y, link.obstacle_velocity.z)
                        if link.frames_seen >= self.depth_min_frames else (0.0, 0.0, 0.0))
                       for link in msg.links
                       if link.valid and np.isfinite(link.distance) and link.distance < self.d_activate + 0.2
                       and link.closest_point_human.z > floor)
        rows = []
        for distance, point, robot, velocity in found:
            if all(np.linalg.norm(np.subtract(point, row[:3])) > 0.01 for row in rows):
                rows.append((*point, *robot, distance, *velocity, age))
            if len(rows) == self.depth_points_max:
                break
        return np.array(rows, dtype=float).reshape(-1, 11)

    def depth_spheres(self, depth, control_points, radii) -> np.ndarray:
        """(n, 8) [x, y, z, r, vx, vy, vz, age] of the depth obstacles (velocity 0 without depth_velocity or below
        velocity_deadband). With depth_match_cbf the point is inflated to
            r = ‖c − o‖ − d − r_c   (≥ 0),
        c the control point that saw it (centre, radius r_c of the closest control point here), o the obstacle
        point, d the distance the CBF uses: at the pose the camera saw, the MPC's gap ‖p − o‖ − r_c − r is the
        CBF's d, blind band included, so the two plan against the same obstacle. Otherwise r = 0."""
        if not len(depth):
            return np.zeros((0, 8))
        r = np.zeros(len(depth))
        if self.depth_match_cbf:
            centres = np.array([cp['position'] for cp in control_points])
            nearest = np.linalg.norm(centres[None, :, :] - depth[:, None, 3:6], axis=2).argmin(axis=1)
            r = np.clip(np.linalg.norm(depth[:, 3:6] - depth[:, :3], axis=1) - depth[:, 6] - radii[nearest],
                        0.0, self.depth_inflation_max)
        velocity = depth[:, 7:10].copy() if self.depth_velocity else np.zeros((len(depth), 3))
        velocity[np.linalg.norm(velocity, axis=1) < self.depth_deadband] = 0.0
        return np.hstack((depth[:, :3], r[:, None], velocity, depth[:, 10:11]))

    def sphere_rows(self, control_points, points, radii, t_ahead=0.0, depth=None, sphere_age=0.0):
        """Distance rows (d̄, a = n̂ᵀJ_c, margin 0) of the spheres and of the depth spheres (depth_spheres, at rest):
        per control point, its closest one if within d_activate. Exact gap ‖p − c‖ − r_c − r, n̂ from the
        centre to p; with sphere_prediction a sphere's centre is moved sphere_age + t_ahead [s] along its velocity.
        t_ahead: from NOW to the node (t0 − now + k·dt); sphere_age: how old the sphere's state is now. 19/11/2026:
        with k·dt alone the plan saw a moving sphere 35-50 ms late (input delay + message age), i.e. 1.2-1.8 cm at
        0.35 m/s: real runs I2_mpc250_sphP / H2_mpc_sphP reached 10.4-10.8 cm with the rows at 12 and no slack."""
        rows = []
        spheres, velocity = self.spheres
        if not len(spheres) and (depth is None or not len(depth)):
            return rows
        n_known = len(spheres)       # the depth spheres come after: no early push on them (set_human_rows)
        moving = velocity if self.sphere_prediction else np.zeros_like(velocity)
        centres = spheres[:, :3] + (sphere_age + t_ahead) * moving
        if depth is not None and len(depth):          # depth spheres [x, y, z, r, v, age]: o + v·min(age + t, cap)
            ahead = np.minimum(depth[:, 7] + t_ahead, self.depth_cap_s)[:, None]
            centres = np.vstack((centres, depth[:, :3] + ahead * depth[:, 4:7]))
            spheres = np.vstack((spheres, depth[:, :4]))
            # past the cap a depth point is held: it no longer moves with the nodes
            moving = np.vstack((moving, np.where(ahead < self.depth_cap_s, depth[:, 4:7], 0.0)))
        for p, (point, radius) in enumerate(zip(points, radii)):
            delta = point - centres
            norm = np.linalg.norm(delta, axis=1)
            gaps = norm - radius - spheres[:, 3]
            s = int(np.argmin(gaps)) if len(gaps) else -1
            if s >= 0 and gaps[s] < self.d_activate and norm[s] > 1e-9:
                n_hat = delta[s] / norm[s]   # obstacle -> point: the gap shrinks at n̂ᵀv as the obstacle moves (d_rate)
                rows.append((gaps[s], n_hat @ control_points[p]['jacobian'], 0.0, s < n_known, -float(n_hat @ moving[s])))
        return rows



class MpcHumans:
    """The tracked arms (human_tracker's HumanArmState per side), their forecasters (utils/arm_forecast.py) and branch
    weights, and what a build and a fast tick take from them."""

    ROBOT_HISTORY_S = 1.0                   # [s] of joint states kept for robot_at (an arm state's age is < 0.2 s)

    def __init__(self, active_sides, forecasters, branch_weights, param, capsule_radii, dt, input_delay_s,
                 robot_points=None):
        """robot_points: q -> (control points (P, 3), radii (P,)), for a forecast model that reads the robot."""
        self.active_sides, self.forecasters, self.branch_weights = active_sides, forecasters, branch_weights
        self.robot_points = robot_points
        self.reads_robot = robot_points is not None and any(
            getattr(f.model, 'robot', False) for f in forecasters.values())
        self.robot_states = deque()          # (time [s], q), oldest first
        self.capsule_radii, self.dt, self.input_delay_s = capsule_radii, dt, input_delay_s
        self.d_activate = float(param('d_activate'))
        self.k_sigma = float(param('k_sigma'))
        self.margin_max = float(param('margin_max'))
        self.arm_d_rate = bool(param('arm_d_rate'))
        self.fresh_arm_rows = bool(param('fresh_arm_rows'))
        self.t_blind = float(param('t_blind'))
        self.max_state_age_s = float(param('max_state_age_s'))
        self.fresh_max_m = float(param('fresh_max_m'))
        self.latest_arm_states = {side: None for side in active_sides}   # (msg, receipt time)

    def robot_state(self, t, q):
        """A joint state at the node's time t [s] (kept only for a model that reads the robot)."""
        if not self.reads_robot:
            return
        if self.robot_states and t < self.robot_states[-1][0]:
            self.robot_states.clear()        # the time went back: a bag looped
        self.robot_states.append((float(t), np.array(q, dtype=float)))
        while self.robot_states[0][0] < t - self.ROBOT_HISTORY_S:
            self.robot_states.popleft()

    def robot_at(self, stamp):
        """The robot at an image's capture stamp [s], as the forecast model reads it: (control points (P, 3),
        radii (P,), TCP velocity (3,) over the tracker's period before); None without joint states or model."""
        if not self.reads_robot or not self.robot_states:
            return None
        times = np.array([t for t, _ in self.robot_states])
        q_at = lambda s: self.robot_states[int(np.argmin(np.abs(times - s)))][1]
        points, radii = self.robot_points(q_at(stamp))
        before, _ = self.robot_points(q_at(stamp - FRAME_DT))
        return points, radii, (points[-1] - before[-1]) / FRAME_DT

    def arm_state(self, msg, side, now, robot=None):
        """Every state, not only the one a cycle reads: the conformal margin scores them all. robot: robot_at the
        state's stamp (computed here when None)."""
        self.latest_arm_states[side] = (msg, now)
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if robot is None:
            robot = self.robot_at(stamp)
        self.forecasters[side].update(stamp, *extract_human_keypoints(msg), np.array(msg.measured, dtype=bool),
                                      robot=robot)
        return robot

    def body(self, msg):
        """The person's body points of a frame (utils/arm_forecast.py BODY_POINTS, NaN: not seen), to every arm's
        forecaster; the tracker sends them before that frame's arm states."""
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        points = np.array([[p.position.x, p.position.y, p.position.z] for p in msg.poses])
        for forecaster in self.forecasters.values():
            forecaster.add_body(stamp, points)

    def forecast(self, arms, points, point_radii, n_steps):
        """Each arm's forecast along the horizon (arm['keypoints'] (M, N, 4, 3) per mode, arm['margins'] (N,) per
        step, its capsules), τ counting from the image: its latency, input_delay_s and k·dt. Returns the leader:
        the arm closest to the robot at step 1, whose modes the branches follow."""
        leader, leader_distance = None, np.inf
        for arm in arms:
            taus = arm['latency'] + self.input_delay_s + self.dt * np.arange(1, n_steps + 1)
            arm['keypoints'] = arm['forecaster'].forecast(taus)
            sigmas = sigma_along_horizon(arm['P_pp'], arm['P_pv'], arm['P_vv'], arm['valid'], taus)
            arm['margins'] = arm['forecaster'].add_to_calibration(taus, arm['keypoints'], points, point_radii, sigmas)
            arm['capsules'] = [c for c, (a, b) in enumerate(CAPSULE_KEYPOINTS) if arm['valid'][a] and arm['valid'][b]]
            arm['starts'] = [CAPSULE_KEYPOINTS[c][0] for c in arm['capsules']]
            arm['ends'] = [CAPSULE_KEYPOINTS[c][1] for c in arm['capsules']]
            # The most probable mode at step 1 (the lead mode with branch weights: modes may be in fixed order)
            keypoints = arm['keypoints'][self.branch_weights[arm['side']].lead if self.branch_weights else 0, 0]
            if arm['capsules']:
                distance = points_to_capsules(points[0], point_radii, keypoints[arm['starts']], keypoints[arm['ends']],
                                              self.capsule_radii[arm['capsules']])[0].min()
                if distance < leader_distance:
                    leader, leader_distance = arm, distance
        return leader

    def mode_weights(self, problem, leader, points, point_radii, now):
        """The branches' weights: the leader's mode probabilities, through its branch weights (utils/branch_weights.py)
        when the plan has one branch per mode; sets problem.lead_branch."""
        weights = None if leader is None else leader['forecaster'].probabilities
        problem.lead_branch = None
        if leader is not None and self.branch_weights is not None and leader['capsules'] \
                and leader['keypoints'].shape[0] == problem.n_branches:
            # Each mode's smallest distance from the plan along the horizon, for the saturation
            kp, caps = leader['keypoints'], leader['capsules']
            mode_distance = points_to_capsules(points[None], point_radii, kp[:, :, leader['starts']],
                                               kp[:, :, leader['ends']], self.capsule_radii[caps])[0] \
                .reshape(kp.shape[0], -1).min(axis=1)
            bw = self.branch_weights[leader['side']]
            weights = bw.update(now.nanoseconds * 1e-9, leader['forecaster'].raw_probabilities, mode_distance)
            problem.lead_branch = bw.lead
        return weights

    def add_rows(self, problem, lin, points, point_radii, q_bar, arms, leader, sphere_rows, t0):
        """Human rows at each step of each branch: the K control-point / capsule pairs closest to the arms where the
        forecast puts them, merged with the spheres' rows (sphere_rows[k]) (set_human_rows):
            d̄ + a·(q_k − q̄_k) ≥ d_safe + δ + m,   a = n̂ᵀ J_c(q̄_k)
        Branch i answers for mode i of the leader and for all the modes of any other arm. The margin m widens with
        the forecast uncertainty at τ:
            conformal  m = min(q̂·σ_arm(τ), margin_max), q̂ calibrated on the error of these distances (arm_forecast)
            sigma      m = min(k_sigma·σ, margin_max),  σ² = n̂ᵀ(Σ_pp + τ(Σ_pv + Σ_pvᵀ) + τ²Σ_vv)n̂
        with Σ = (1−α)²Σ_a + α²Σ_b between the capsule's two keypoints (as human_distance), also while the
        conformal margin is not calibrated yet (NaN). With fresh_arm_rows the arm rows are kept in problem.fresh
        for the fast ticks (fresh_arm_offsets)."""
        n_steps = problem.n_steps
        fresh_rows = []   # (human row index, k, side, keypoint i, keypoint j, α, n̂) of the arm rows (fresh_arm_rows)
        for branch in range(problem.n_branches):
            for k in range(1, n_steps + 1):
                # (arm, mode, capsule) and the axis ends of each capsule of this branch at step k
                owners, starts, ends = [], [], []
                for arm in arms:
                    for mode in ((branch,) if arm is leader else range(arm['keypoints'].shape[0])):
                        keypoints = arm['keypoints'][mode, k - 1]
                        owners += [(arm, mode, c) for c in arm['capsules']]
                        starts.append(keypoints[arm['starts']])
                        ends.append(keypoints[arm['ends']])
                rows = []   # (d̄, a, m) of the closest pairs: the arms', then merged with the spheres'
                if owners:
                    radii = self.capsule_radii[[c for _, _, c in owners]]
                    distances, gaps, alphas = points_to_capsules(points[k - 1], point_radii, np.concatenate(starts),
                                                                 np.concatenate(ends), radii)
                    closest = distances.argmin(axis=1)
                    d_cp = distances[np.arange(len(closest)), closest]
                    for p in np.argsort(d_cp):
                        gap = gaps[p, closest[p]]
                        if d_cp[p] >= self.d_activate or len(rows) == problem.n_pairs:
                            break
                        if np.linalg.norm(gap) < 1e-9:
                            continue   # on the capsule axis: no normal (the CBF below still acts)
                        n_hat = gap / np.linalg.norm(gap)
                        arm, mode, c = owners[closest[p]]
                        margin = arm['margins'][k - 1]
                        if np.isnan(margin):
                            i, j = CAPSULE_KEYPOINTS[c]
                            alpha = alphas[p, closest[p]]
                            blend = lambda P: (1.0 - alpha) ** 2 * P[i] + alpha ** 2 * P[j]
                            P_pv = blend(arm['P_pv'])
                            tau = arm['latency'] + self.input_delay_s + k * self.dt
                            sigma2 = n_hat @ (blend(arm['P_pp']) + tau * (P_pv + P_pv.T) + tau ** 2 * blend(arm['P_vv'])) @ n_hat
                            margin = self.k_sigma * np.sqrt(max(sigma2, 0.0))
                        rate = 0.0
                        if self.arm_d_rate:
                            # the capsule point's velocity along the forecast at step k: −n̂ᵀv moves the row
                            # with the arm during the fast re-solves (refresh t_shift), as a sphere's
                            i, j = CAPSULE_KEYPOINTS[c]
                            track = arm['keypoints'][mode]
                            k0 = max(k - 2, 0)
                            v_kp = (track[k0 + 1] - track[k0]) / self.dt if n_steps > 1 else np.zeros_like(track[0])
                            alpha = alphas[p, closest[p]]
                            rate = -float(n_hat @ ((1.0 - alpha) * v_kp[i] + alpha * v_kp[j]))
                        i_kp, j_kp = CAPSULE_KEYPOINTS[c]
                        rows.append((d_cp[p], n_hat @ lin[k - 1][3][p]['jacobian'], min(margin, self.margin_max), True, rate,
                                     (arm['side'], i_kp, j_kp, float(alphas[p, closest[p]]), n_hat)))
                rows = sorted(rows + sphere_rows[k], key=lambda row: row[0])[:problem.n_pairs]
                if rows:
                    problem.set_human_rows(k, [row[1] for row in rows], [row[0] for row in rows],
                                           [row[2] for row in rows], q_bar[k - 1], branch, [row[3] for row in rows],
                                           [row[4] for row in rows])
                    first = problem._human_index(k, branch)
                    fresh_rows += [(first + jj, k) + row[5] for jj, row in enumerate(rows) if len(row) > 5]
        if self.fresh_arm_rows and fresh_rows:
            problem.fresh = {
                'index': np.array([r[0] for r in fresh_rows]), 'k': np.array([r[1] for r in fresh_rows], float),
                'side': np.array([r[2] for r in fresh_rows]), 'i': np.array([r[3] for r in fresh_rows]),
                'j': np.array([r[4] for r in fresh_rows]), 'alpha': np.array([r[5] for r in fresh_rows]),
                'n': np.array([r[6] for r in fresh_rows]), 't0': t0,
                'ref': {arm['side']: arm['state'] for arm in arms}}


    def human_arms(self, now):
        """The tracked arms usable this cycle, each a dict of:

        forecaster (its ArmForecaster), valid (4,), P_pp, P_pv, P_vv (4, 3, 3) Kalman
        covariance blocks, and latency [s]: how old the image is, where the forecast starts.
        A side not refreshed for max_state_age_s, or without valid keypoints, is left out.
        """
        arms = []
        for side in self.active_sides:
            if self.latest_arm_states[side] is None:
                continue
            msg, received = self.latest_arm_states[side]
            if (now - received).nanoseconds * 1e-9 > self.max_state_age_s or not any(msg.keypoint_valid):
                continue
            P_pp, P_vv, P_pv, _ = extract_human_covariances(msg)
            latency = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            if not 0.0 <= latency <= MAX_IMAGE_LATENCY_S:
                latency = (now - received).nanoseconds * 1e-9 + self.t_blind
            arms.append({'forecaster': self.forecasters[side], 'valid': np.array(msg.keypoint_valid, dtype=bool),
                         'P_pp': P_pp, 'P_pv': P_pv, 'P_vv': P_vv, 'latency': latency, 'side': side,
                         'state': self.arm_snapshot(msg, now, received)})
        return arms


    def arm_snapshot(self, msg, now, received):
        """(image time [s, node clock], keypoints (4, 3), velocities (4, 3), valid (4,)) of an arm state, its time as
        human_arms counts the latency."""
        latency = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
        if not 0.0 <= latency <= MAX_IMAGE_LATENCY_S:
            latency = (now - received).nanoseconds * 1e-9 + self.t_blind
        p, v, valid = extract_human_keypoints(msg)
        return (now.nanoseconds * 1e-9 - latency, np.asarray(p, float), np.asarray(v, float), np.asarray(valid, bool))

    def fresh_arm_offsets(self, problem, now) -> None:
        """Fresh distances on a fast tick (fresh_arm_rows, 3/12/2026): the arm rows of the build were placed where the
        forecast from the arm state of the build put the arm; a newer state moves each row's capsule point at node k
        (time t0_build + k·dt) by
            Δp = (p_new + v_new·(t_k − t_new)) − (p_b + v_b·(t_k − t_b))      (the two states extrapolated alike)
        and its distance by Δd = −n̂·Δp (n̂ from the arm to the robot). Only the newer information enters: with the
        build's own state Δp = 0. Before, the 250 Hz ticks saw a new arm state only at the next build (20-40 ms with
        the build process): on the robot the MPC's evasion started ~40 ms after the CBF's (3/12/2026)."""
        fresh = problem.fresh
        if fresh is None or not len(fresh['index']):
            problem.set_fresh_offsets([], [])
            return
        delta = np.zeros(len(fresh['index']))
        for side, (t_b, p_b, v_b, _) in fresh['ref'].items():
            state = self.latest_arm_states.get(side)
            if state is None:
                continue
            t_n, p_n, v_n, valid = self.arm_snapshot(state[0], now, state[1])
            if t_n <= t_b + 1e-6:
                continue
            rows = np.nonzero(fresh['side'] == side)[0]
            if not len(rows):
                continue
            t_k = fresh['t0'] + self.dt * fresh['k'][rows]                        # (R,)
            i, j, alpha = fresh['i'][rows], fresh['j'][rows], fresh['alpha'][rows]
            ok = valid[i] & valid[j]
            dp_i = (p_n[i] - p_b[i]) + v_n[i] * (t_k - t_n)[:, None] - v_b[i] * (t_k - t_b)[:, None]
            dp_j = (p_n[j] - p_b[j]) + v_n[j] * (t_k - t_n)[:, None] - v_b[j] * (t_k - t_b)[:, None]
            dp = (1.0 - alpha)[:, None] * dp_i + alpha[:, None] * dp_j
            d = -np.einsum('rc,rc->r', fresh['n'][rows], dp)
            delta[rows] = np.where(ok, np.clip(d, -self.fresh_max_m, self.fresh_max_m), 0.0)
        problem.set_fresh_offsets(fresh['index'], delta)



class MpcStats:
    """What the summary line reports since the last one: the builds (whole control_loop ms, period ms), the branch
    return (λ, λ target, IK error), the fast re-solves (solve ms, period ms, whole tick ms) and their failures, the
    shield rows (rows on u_0, violation m/s²)."""

    def __init__(self):
        self.build, self.branch, self.fast, self.shield = [], [], [], []
        self.fast_failures = 0

    def build_line(self, sing_window, branch_weights) -> str:
        """' | build: ...' of the builds since the last summary line (whole control_loop, period)."""
        if not self.build:
            return ''
        b = np.array(self.build)
        period = b[np.isfinite(b[:, 1]), 1]
        self.build.clear()
        branch = ''
        if self.branch:
            w = np.array(self.branch)
            self.branch.clear()
            branch = f' | branch: λ {w[-1, 0]:.2f} (max {w[:, 0].max():.2f}, target max {w[:, 1].max():.2f}), IK {1e3 * w[:, 2].max():.1f} mm'
        if sing_window:
            w = np.array(sing_window, dtype=float)
            sing_window.clear()
            branch += (f' | sing: shoulder {100 * w[:, 0].min():.0f} cm, j5 {np.degrees(w[:, 1].min()):.0f}°,'
                       f' rows {100 * np.mean(w[:, 2] > 0):.0f} % of builds'
                       + (f', off the task side {100 * np.mean(w[:, 3] > 0):.0f} %' if np.any(w[:, 3] > 0) else ''))
        if branch_weights:
            branch += ' | weights: ' + ', '.join(f'{side} {bw.summary()}' for side, bw in branch_weights.items())
        return branch + (f' | build: {np.median(b[:, 0]):.1f} ms median {b[:, 0].max():.1f} max'
                + (f', period {np.median(period):.1f} ms median {period.max():.1f} max' if len(period) else ''))

    def fast_line(self) -> str:
        """' | fast: n solves, ...' of the fast re-solves since the last summary line."""
        if not self.fast:
            return ' | fast: none'
        f = np.array(self.fast)
        period = f[np.isfinite(f[:, 1]), 1]
        line = (f' | fast: {len(f)} solves, {self.fast_failures} failed, solve {np.median(f[:, 0]):.2f} ms median'
                f' {f[:, 0].max():.2f} max, tick {f[:, 2].max():.2f} ms max'
                + (f', period {np.median(period):.1f} ms median {period.max():.1f} max' if len(period) else ''))
        self.fast.clear()
        self.fast_failures = 0
        if self.shield:
            w = np.array(self.shield)
            line += (f' | shield: rows {np.median(w[:, 0]):.0f} median, u_0 short of them {100 * np.mean(w[:, 1] > 0.05):.1f} %'
                     f' (max {w[:, 1].max():.2f} m/s²)')
            self.shield.clear()
        return line


def tcp_targets(robot, p_all, q0, rejoin_speed, dt, fast=False) -> np.ndarray:
    """(N, 3) TCP targets of steps 1..N from the preview p_all (N + 1, 3) at t0 + k·dt: p_ref,k minus the share
    of the lag e_0 = p_ref,0 − p(q_0) still allowed at step k (rejoin_speed: it shrinks by at most
    rejoin_speed·k·dt), target_k = p_ref,k − e_0·max(0, 1 − rejoin_speed·k·dt/|e_0|)."""
    targets = np.array(p_all[1:], dtype=float)
    if rejoin_speed > 0.0:
        lag = p_all[0] - robot.tcp_position(q0, fast)
        norm = float(np.linalg.norm(lag))
        if norm > 1e-9:
            k = np.arange(1, len(targets) + 1)
            targets -= lag[None, :] * np.maximum(0.0, 1.0 - rejoin_speed * k * dt / norm)[:, None]
    return targets


def sample_task_reference(msg, t_query):
    """The task preview at the absolute times t_query: (p (n, 3), R (n, 3, 3)).

    Linear interpolation of the positions, slerp of the orientations; before the
    first and after the last preview point the ends are held.
    """
    times, positions, quats = ee_trajectory_arrays(msg)
    times = times + Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
    t = np.clip(t_query, times[0], times[-1])
    p = np.column_stack([np.interp(t, times, positions[:, axis]) for axis in range(3)])
    if len(times) < 2:
        return p, np.repeat(Rotation.from_quat(quats[:1]).as_matrix(), len(t), axis=0)
    return p, Slerp(times, Rotation.from_quat(quats))(t).as_matrix()


# ── The build's terms and rows (control_loop steps 4-5) ─────────────────────────────────────────────────────

def position_scale(cfg, p_all, s_dot, dt):
    """Position weight per step / w_position, high where the task stops and transit_scale of it where it moves:
        s + (1 − s)·exp(−(v_k / stop_speed)²),  v_k = |p_ref,k − p_ref,k−1| / (dt·s_dot)
    v_k is the task's own speed: the preview slows with the clock (s_dot) and stands still when it stalls, so below
    s_dot 0.1 the caller keeps the last weights (None)."""
    if s_dot < 0.1:
        return None
    v = np.linalg.norm(np.diff(p_all, axis=0), axis=1) / (dt * s_dot)
    return cfg.transit_scale + (1.0 - cfg.transit_scale) * np.exp(-(v / cfg.stop_speed) ** 2)


def add_task_terms(problem, cfg, lin, q_bar, R_ref, targets, position_scale, task_scale, joint_targets, W_posture):
    """Task terms ‖C q_k − r‖²_W of steps 1..N, Gauss-Newton around q̄_k (add_tracking_term):
      TCP position     C = J̄_v,  r = target_k − p̄ + J̄_v q̄_k
      TCP orientation  e_R = log(R_ref R̄ᵀ)^∨ = −R_ref so3_log(R_refᵀ R̄),  C = −J̄_ω,  r = −e_R − J̄_ω q̄_k
                       (|e_R| capped at rot_err_max, as the PD commander's: a tilt pulled back as if at most that)
      posture          C = I, r = joint_targets_k (the null space)"""
    for k in range(1, problem.n_steps + 1):
        W_task = task_scale * np.diag([cfg.w_position * position_scale[k - 1]] * 3 + [cfg.w_orientation] * 3)
        p, R, J = lin[k - 1][:3]
        q_lin = q_bar[k - 1]
        e_R = -R_ref[k - 1] @ so3_log(R_ref[k - 1].T @ R)
        angle = float(np.linalg.norm(e_R))
        if cfg.rot_err_max > 0.0 and angle > cfg.rot_err_max:
            e_R *= cfg.rot_err_max / angle
        target = targets[k - 1]
        e_p = target - p
        C = np.vstack((J[:3], -J[3:]))
        r = np.hstack((e_p + J[:3] @ q_lin, -e_R - J[3:] @ q_lin))
        problem.add_tracking_term(k, C, r, W_task, target=target, d_target=D_TARGET)
        problem.add_tracking_term(k, np.eye(NUM_JOINTS), joint_targets[k - 1], W_posture)


def add_robot_rows(problem, cfg, lin, points, point_radii, q_bar, qd_bar):
    """The rows of the robot itself at each node of the previous plan q̄_k, q̇̄_k:
      table      z̄_c + J_z,c·(q_k − q̄_k) ≥ table_height + table_margin + r_c, the table_points lowest points
      workspace  the workspace box on the tool points (MpcRobot.kinematics): z ≥ z_min, z ≤ z_max, √(x² + y²) ≤ reach_max
      self-coll. ḡ + n̂ᵀ(J_a − J_b)(q_k − q̄_k) ≥ sc_margin, the CBF's capsule pairs closest at q̄_k
    (the singularity rows, MpcRobot.sing_rows, and the speed rows, add_speed_rows, follow)"""
    if cfg.table_points > 0:
        heights = points[:, :, 2] - point_radii          # (N, P): bottom of each point
        for k, branch in problem.nodes:
            lowest = np.argsort(heights[k - 1])[:cfg.table_points]
            cps = lin[k - 1][3]
            problem.set_table_rows(k, [cps[p]['jacobian'][2] for p in lowest], points[k - 1, lowest, 2],
                                   point_radii[lowest], q_bar[k - 1], branch)
    if cfg.workspace_rows:
        for k, branch in problem.nodes:
            ws_p, ws_J = lin[k - 1][5]
            problem.set_workspace_rows(k, ws_p, ws_J, q_bar[k - 1], branch)
    if cfg.sc_rows > 0:
        for k, branch in problem.nodes:
            sc_a, sc_gap = lin[k - 1][6]
            if len(sc_gap):
                problem.set_sc_rows(k, sc_a, sc_gap, q_bar[k - 1], branch)


def add_speed_rows(problem, cfg, lin, qd_bar):
    """Speed rows: v̂ᵀJ_p(q̄_k)·q̇_k ≤ speed_max per point of utils/arm_speed.py, along the direction the previous plan
    moves it at step k (only where it moves it faster than speed_activate_frac of that)."""
    if cfg.speed_points <= 0:
        return
    for k, branch in problem.nodes:
        J_speed = lin[k - 1][4]                       # (P, 3, 6)
        v_pts = J_speed @ qd_bar[k - 1]               # (P, 3) at the previous plan
        speeds = np.linalg.norm(v_pts, axis=1)
        rows = [(v_pts[p] / speeds[p]) @ J_speed[p] for p in range(len(speeds))
                if speeds[p] >= cfg.speed_activate_frac * cfg.speed_max and speeds[p] > 1e-9]
        if rows:
            problem.set_speed_rows(k, rows, branch)
