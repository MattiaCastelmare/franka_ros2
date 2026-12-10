#!/usr/bin/env python3
"""Grasp pose node of grasp_method:=rl: the grasp chosen by a policy trained with reinforcement learning in simulation on
procedural objects only (utils/rl_grasp.py; training code and results in .hand_tmp/rl_grasp, report of 1/11/2026), instead of
HGGD + the hand-written preferences of grasp_method:=improved (handover_grasp_prior.py).

  input    the node's D405 frame: depth, the object region (grasp node mask), the D405 pose (handover_grasp.py)
  policy   object points + the depth points within 6 cm of the object (the giver's hand) -> grasp; the policy's mean and
           n_samples draws from its distribution, ranked mean first, go to the node's checks (hand skeleton clearance,
           object between the fingers, collisions with the D405 points) as HGGD's grasps would
  rejected grasps the executor could not reach (/handover/grasp_rejected) are ranked last for reject_s, as in
           handover_grasp_prior.py; an object on an upturned palm uses that node's smaller hand margin (PALM_UP_GAP)
  run      handover_grasp_rl.py pose --ros-args -p policy_path:=<weights>; the executor role is handover_grasp_wait.py
"""

import os
import time
import sys
import threading

import cv2
import numpy as np
from std_msgs.msg import Float32MultiArray
import rclpy
import torch
from rclpy.executors import ExternalShutdownException

import grasp_pose_hggd as HG
import grasp_pose_prior as HP
from franka_experiments.utils import rl_grasp as RL

MODELS = '/ros2_ws/src/franka_experiments/models/rl_grasp'
POLICY = os.path.join(MODELS, 'policy_mm6.pt')  # defaults: the best configuration (4/11, full sim 38/55)
def feasible_tcp(P, p, R):
    """10/12/2026: per grasp (Franka TCP p, R: z approach, y closing), True when neither the Franka Hand's body nor the D405 + mount
    (in one of the two symmetric headings) has cloud points P (base) inside its box (TCP frame; HG constants, + margins)."""
    q = np.einsum('nmk,nkj->nmj', P[None] - p[:, None], R)          # points in each TCP frame: x, y closing, z approach
    x, y, z = q[..., 0], q[..., 1], q[..., 2]
    m = HG.HAND_MARGIN
    body = ((np.abs(x) < HG.HAND_BOX_Z[1] + m) & (np.abs(y) < HG.HAND_BOX_Y[1] + m)
            & (z > HG.HAND_BOX_X[0] - m) & (z < HG.HAND_BOX_X[1] + m)).sum(1) >= HG.CAM_MIN_PTS   # 10/12 15:40: the measured hull
    mc = HG.CAM_MARGIN
    def cam(sg):   # the D405 box at TCP (-0.059, -0.009, -0.0415) +- (0.021, 0.021, 0.0115), the mount 4.5 cm behind it
        xs, ys = sg * x, sg * y
        return ((xs > -0.059 - 0.021 - mc) & (xs < -0.059 + 0.025 + mc) & (ys > -0.031 - mc) & (ys < 0.013 + mc)
                & (z > -0.0415 - 0.0115 - 0.045 - mc) & (z < -0.0415 + 0.0115 + mc)).sum(1) >= HG.CAM_MIN_PTS
    return ~body & ~(cam(1.0) & cam(-1.0))


DEPTH0 = 0.02  # graspnet depth of the candidates: the published pose is t + depth * approach = the TCP


class RLPoseNode(HP.PriorPoseNode):
    def __init__(self):
        super().__init__()
        self._setup_policy()
        if self.backend is None:  # HGGD missing: the node's threads were not started, the policy does not need it
            self.job, self.job_ready = None, threading.Event()
            threading.Thread(target=self.worker, daemon=True).start()
            threading.Thread(target=self.selector, daemon=True).start()
        self.backend = self.rl_grasps
        self.get_logger().info(f'grasp backend: RL policy ({"multimodal" if self.multimodal else "unimodal"}, '
                               f'{"evaluator, " + str(self.n_candidates) + " candidates" if self.gq is not None else "no evaluator"})')

    def _setup_policy(self):
        """Parameters and networks of the policy (shared with the hybrid node)."""
        par = lambda n, v: self.declare_parameter(n, v).value
        self.n_samples = int(par('n_samples', 15))
        # extra_backend (14/11/2026, the user: "a net of the literature, with a filter, real time"): the grasps of a literature net
        # (.hand_tmp/extnets/tools/<name>_backend.py, e.g. rngnet, hggd, graspgen) join the policy's candidates, converted to its
        # actions (RL.action_of_batch) and scored by the same evaluator (it knows the hand and the FR3 fingers): the net proposes,
        # the evaluator chooses. extra_top: how many of the net's best grasps. '' = off (as before)
        self.extra_name = str(par('extra_backend', ''))
        self.extra_top = int(par('extra_top', 30))
        self.extra = None
        if self.extra_name:
            sys.path.insert(0, str(par('extra_tools', '/ros2_ws/src/.hand_tmp/extnets/tools')))
            import importlib
            self.extra = importlib.import_module(f'{self.extra_name}_backend').Backend()
            self.get_logger().info(f'extra candidates: {self.extra_name} (net proposals scored by the evaluator)')
        # the executor goes approach_overshoot_m past the published pose (REF_A5: 1 cm); the policy chose where the fingers must
        # be: the pose goes out that much back along the approach (2/11: uncompensated, in the full simulation the fingertips
        # reached the palm next to objects lying on it, 15 of 55 hand-overs touched the hand)
        self.overshoot = float(par('executor_overshoot_m', 0.0))  # 5/11: 1 cm back cost 13/55 in the full sim
        sd = torch.load(str(par('policy_path', POLICY)), map_location='cpu')
        self.multimodal = any(k.startswith('heads.') for k in sd)  # mm.py: K proposals ordered by score
        self.net = RL.MMPolicy(k=sd['score.2.weight'].shape[0]) if self.multimodal else RL.Policy()
        self.net.load_state_dict(sd)
        self.net.eval()
        # gq.py evaluator: every candidate scored P(held) (1 - P(hand contact)); the node publishes the best that passes its rules
        gq_path = str(par('gq_path', os.path.join(MODELS, 'gq4.pt')))
        self.gq = None
        if gq_path and os.path.exists(gq_path):
            # on the GPU when there is one (3/11: on one CPU thread 45 ms per 74 candidates, x3 with the CEM refinement:
            # the single-threaded pose node fell from ~107 to ~16 cycles per 5 s and the executor waited without grasps)
            self.gq_dev = 'cuda' if torch.cuda.is_available() else 'cpu'
            self.gq = RL.GQNet()
            self.gq.load_state_dict(torch.load(gq_path, map_location='cpu'))
            self.gq.to(self.gq_dev).eval()
        self.n_candidates = int(par('n_candidates', 64))
        # min_quality (3/11): publish only candidates the evaluator scores >= this (P(held) (1 - P(contact))). The executor locks
        # the first reachable grasp and keeps it; in the full simulation that was a grasp from the first, partial D405 views
        # of the approach (training env: 6 % held from the start-posture view, 79 % from the end of the approach). 0 = off
        self.min_quality = float(par('min_quality', 0.0))
        # 3/11 (training env2 RL_LOCALW / RL_PRIM / RL_RIM / RL_CEM / RL_TOP_BONUS / RL_OFFSET_M): the opening from the piece between
        # the fingers, shape-primitive and rim candidates, cross-entropy refinement on the evaluator, a tie-break for grasps
        # from above, TCP offsets up to offset_m from the visible centroid. Training (held, new GSO / YCB / holdout sets):
        # 74 -> 81 % validation, 69 -> 79 % unseen objects. Off by default (the defaults keep the 2/11 behaviour)
        RL.LOCAL_WIDTH = bool(par('local_width', True))
        self.centre_bonus = float(par('centre_bonus', 0.0))
        # 11/11: the same term as a penalty only (centred grasp unchanged, off-centre down to -centre_bonus): the published
        # score is never raised, so the executor's score-gated lock does not come earlier (centre_bonus alone lost 6/57)
        self.centre_penalty = bool(par('centre_penalty', False))
        # 12/11/2026 night (1597 full-sim hand-overs of 1-11/11: pad centre >= 1 cm OUTSIDE the object -> held 70%, inside 94-95%; 27% of
        # the locks were such fingertip grasps and made over half of the drops): every candidate also as a DEEPER copy, its pad centre
        # deepen_m inside the first object surface met between the pads along the approach (at most deepen_max_m deeper). The copy is
        # preferred, the original stays as the fallback: the node's checks (hand, bones, collisions) decide which one is free. 0: off
        self.deepen_m, self.deepen_max_m = float(par('deepen_m', 0.0)), float(par('deepen_max_m', 0.025))
        self.pub_extent = (self.create_publisher(Float32MultiArray, '/handover/grasp_extent', 10)
                           if bool(par('publish_extent', False)) else None)
        RL.OFFSET_M = float(par('offset_m', 0.08))
        self.policy_offset = float(par('policy_offset_m', 0.08))  # 0.08 for a policy distilled on the 8 cm range (3/11)
        self._t_rl, self._parts, self._tm = [], {}, [0.0]
        # RL_DUMP=<dir> (4/11, diagnosis of the full simulation): every RL_DUMP_EVERY-th frame, what the node saw and chose, with
        # the simulation's ground truth (TF grasp_sim_object / grasp_sim_hand, /grasp_sim/held) to rebuild the scene offline
        self.dump_dir, self.dump_every, self._ndump, self._held = os.environ.get('RL_DUMP', ''), int(os.environ.get('RL_DUMP_EVERY', 3)), 0, ''
        if self.dump_dir:
            from std_msgs.msg import String
            os.makedirs(self.dump_dir, exist_ok=True)
            self.create_subscription(String, '/grasp_sim/held', lambda m: setattr(self, '_held', m.data), 10)
        self.prim, self.rim = bool(par('prim_candidates', True)), bool(par('rim_candidates', True))
        # 10/11: rim candidates from the fitted rim circle (RL.rim_candidates2), palm-up candidates along the object's narrow
        # axis at several heights (RL.palm_candidates2), and top-down approaches allowed on a hand that is not turned down
        # (palm_top_deg > 0: within this angle of the vertical the palm-side rule does not apply; 0 = the rule as before)
        self.rim_v2, self.palm_v2 = bool(par('rim_v2', False)), bool(par('palm_v2', False))
        # thin walls of any shape at the top of the visible object, one finger on each side (RL.wall_candidates, 10/11 evening:
        # tape ring, bowl, jar; in the training env on the never-seen frames the tape went from 0.66 to 0.89 held); False = off
        self.wall_v2 = bool(par('wall_v2', False))
        self.palm_top_deg = float(par('palm_top_deg', 0.0))
        # the user's rule for an open container (the cup: on the rim, one finger in and one out): the rim candidates the evaluator
        # does not reject (score >= rim_min_score) get rim_bonus. Dumps of 10/11: rim candidates hold 0.91-0.98 in env2, the
        # evaluator's own choice on the cup 0.66; a rim is found on 3.5 % of the frames of the other objects
        self.rim_bonus, self.rim_min_score = float(par('rim_bonus', 0.0)), float(par('rim_min_score', 0.25))
        self.cem_iters, self.top_bonus = int(par('cem_iters', 1)), float(par('top_bonus', 0.03))
        # 5/12/2026: the H2R bench's hand-aware candidates and evaluator inputs (franka_experiments/utils/handover_candidates.py,
        # checked equal to the bench, .hand_tmp/h2r/tools/check_handover_candidates.py). h2r_candidates: comma list of cupline,
        # edge, palmaxis, boxside, parts, recentre; gq5_kp / gq5_vec: the evaluator also sees the 21 hand points / the palm ->
        # object axis (gq5h8 was trained with both). The configuration of 80 % on the never-seen test2 objects:
        # config/grasp_h2r80.yaml
        self.h2r = {s.strip() for s in str(par('h2r_candidates', '')).split(',') if s.strip()}
        self.gq5_kp, self.gq5_vec = bool(par('gq5_kp', False)), bool(par('gq5_vec', False))
        # 7/12/2026: the H2R bench's choice over the frames (utils.handover_candidates.TemporalMemory): temporal on = memory of the
        # best grasps across frames + consensus score; temporal_lockn: frames a grasp must be seen in before it is published at a
        # lockable score (the executor's lock_min_score, temporal_lock); temporal_fsafe / temporal_fslow: the graded hand margin of
        # the unsure grasps. All off by default (the node unchanged)
        self.tmem = None
        if bool(par('temporal', False)):
            from franka_experiments.utils import handover_candidates as HCm
            self.tmem = HCm.TemporalMemory(tk=int(par('temporal_tk', 8)), hyst=float(par('temporal_hyst', 0.05)),
                                           lockn=int(par('temporal_lockn', 1)), lock=float(par('temporal_lock', 0.9)),
                                           fsafe=float(par('temporal_fsafe', 0.0)), fslow=float(par('temporal_fslow', 0.0)))
        self._hc = None
        if self.h2r or self.gq5_kp or self.gq5_vec:
            from franka_experiments.utils import handover_candidates
            self._hc = handover_candidates
        self.cem_n = int(par('cem_samples', 48))
        self.cem_families = int(par('cem_families', 1))
        self.robust_top_k = int(par('robust_top_k', 0))
        self.robust_samples = int(par('robust_samples', 8))
        self.robust_pos_m = float(par('robust_position_m', 0.003))
        self.robust_angle_deg = float(par('robust_angle_deg', 3.0))
        self._robust_rng = np.random.default_rng(73)
        self.full_view_px = int(par('full_view_px', 30))
        # fuse_s > 0 (4/11 night, the user's idea): object points of the last fuse_s seconds, cut frames included, moved with the
        # palm, join the object of a frame that shows the whole object; only that frame decides. Off by default
        self.fuse_s = float(par('fuse_s', 0.5))  # 5/11: best full-sim combination (43/55)
        self.cut_fallback_s = float(par('cut_fallback_s', 0.0))
        self.fuse_move = float(par('fuse_max_palm_move_m', 0.03))
        self.fuse_turn = np.cos(np.radians(float(par('fuse_max_turn_deg', 15.0))))
        self._fuse = []
        self.early_full_view = bool(par('early_full_view', False))
        RL.CONTEXT_CPU_MAX = int(par('context_cpu_max', 6000))  # context on the CPU (KD-tree) on <= this many points; 0: GPU
        self.finger_cut = bool(par('finger_cut', True))  # object pixels on the finger bones go to the context (4/11)
        RL.FP16 = bool(par('fp16', True))  # evaluator 5 in half precision on the GPU (4/11: 5.7 vs 9.2 ms per call)
        # 9/12/2026 (bench of the lab PC: gq5d5, alpha 3, one new offer under 0.35 -> 86.8 % held, 3.1 % hand contacts on the 6 sets):
        # gq5_cw = alpha in the evaluator's score P(held) x (1 - P(contact))^alpha; 1 = the score as trained (as before). Set before
        # the evaluator and its CUDA graphs are built: the graphs capture the exponent.
        RL.CW = float(par('gq5_cw', 1.0))
        # evaluator 5 (gq5_dir: gq5_0.pt ... ensemble with explicit grasp features, .hand_tmp/rl_grasp/gq5.py; training: chosen
        # grasp held 59.7 % against 55.6 % for evaluator 4, scoreboard +8-40 points); used instead of gq_path when given
        gq5_dir = str(par('gq5_dir', os.path.join(MODELS, 'gq5d')))
        self.gq5 = []
        if gq5_dir and os.path.isdir(gq5_dir):
            dev = 'cuda' if torch.cuda.is_available() else 'cpu'
            for f in sorted(x for x in os.listdir(gq5_dir) if x.startswith('gq5_') and x.endswith('.pt')):
                n = RL.GQ5Net()
                n.load_state_dict(torch.load(os.path.join(gq5_dir, f), map_location='cpu'))
                self.gq5.append(n.to(dev).eval())
            self.gq5_dev = dev
        # gq5_trt: the ensemble as one TensorRT FP16 engine (gq5.onnx in that directory, the .plan built once per GPU), 4/11
        gq5_trt = str(par('gq5_trt', os.path.join(MODELS, 'gq5d_trt')))
        if gq5_trt and RL.CW != 1.0 and os.path.exists(os.path.join(gq5_trt, 'gq5.onnx')):
            # the TensorRT engine returns the combined score of the trained ensemble: it cannot apply gq5_cw
            self.get_logger().warn(f'gq5_cw {RL.CW:g}: the TensorRT engine ignores it, the torch ensemble is used ({gq5_dir})')
            gq5_trt = ''
        if gq5_trt and os.path.exists(os.path.join(gq5_trt, 'gq5.onnx')) and torch.cuda.is_available():
            prof = {'pts': ((1, 256, 4), (128, 256, 4), (512, 256, 4)), 'width': ((1,), (128,), (512,)),
                    'feat': ((1, 21), (128, 21), (512, 21))}
            self.gq5, self.gq5_dev = HG.TrtNet(gq5_trt, 'gq5', prof), 'cuda'
            self.get_logger().info(f'evaluator 5: TensorRT engine {gq5_trt}')
        # cuda_graph: the evaluator replayed as CUDA graphs (RL.GraphScorer, 4/11 night: candidates + CEM 17.7 -> 10.1 ms
        # under the bag's GPU load, same scores up to the random point sampling)
        self.gq5_graph = (RL.GraphScorer(self.gq5, self.gq5_dev, self.max_width)
                          if self.gq5 and bool(par('cuda_graph', True)) and torch.cuda.is_available() else None)
        # the user's rule for an object on an upturned palm (palm_up_rule): the two prescribed grasps among the candidates, only
        # those two approaches, the gripper down to PALM_GAP of the skin
        self.palm_rule = bool(par('palm_up_rule', True))
        self.extra_gap = float(par('extra_hand_gap_m', 0.0))  # 7/11 test: more margin from the hand in the node's checks, default none
        self.rng = np.random.default_rng(0)
        self._kind_n, self._kind_t = {}, 0.0
        self.reach_top_k = int(par('reach_rank_top_k', 0))
        self.reach_weight = float(par('reach_rank_weight', 0.03))
        self._reach_state = None
        if self.reach_top_k > 0:
            from sensor_msgs.msg import JointState
            from franka_experiments.utils.kinematics import (
                generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids, resolve_frame_id)
            from franka_experiments.utils.grasp_reachability import GraspReachability
            model, _ = load_pinocchio_model(generate_urdf_from_xacro())
            self._reach = GraspReachability(model, resolve_arm_joint_ids(model),
                                           resolve_frame_id(model, 'fr3_hand_tcp'))
            self.create_subscription(JointState, '/NS_1/joint_states', self._reach_joints, 10)

    def _reach_joints(self, msg):
        import pinocchio as pin
        values = dict(zip(msg.name, msg.position))
        names = [self._reach.model.names[j] for j in self._reach.joint_ids]
        if not all(n in values for n in names):
            return
        q = pin.neutral(self._reach.model)
        q[self._reach.q_ids] = [values[n] for n in names]
        if np.isfinite(q).all():
            self._reach_state = (HG.stamp(msg), q)

    def observation_ready(self, region):
        if not getattr(self, 'early_full_view', False):
            return True
        margin = self.full_view_px
        if margin <= 0:
            return True
        u, v, w, h = cv2.boundingRect(region.view(np.uint8))
        return w > 0 and h > 0 and u >= margin and v >= margin and u + w <= region.shape[1] - margin \
            and v + h <= region.shape[0] - margin

    def _collision_free(self, points, g, ok, tips, axes):
        free = super()._collision_free(points, g, ok, tips, axes)
        state = getattr(self, '_reach_state', None)
        if getattr(self, 'reach_top_k', 0) <= 0 or state is None:
            return free
        age = self.get_clock().now().nanoseconds * 1e-9 - state[0]
        if not 0 <= age <= 0.25:
            return free
        ids = np.flatnonzero(free)
        ids = ids[np.argsort(-g['score'][ids])[:self.reach_top_k]]
        if not len(ids):
            return free
        started = time.monotonic()
        rotations = np.stack([np.cross(axes[ids, :, 1], axes[ids, :, 0]),
                              axes[ids, :, 1], axes[ids, :, 0]], axis=2)
        factors = self._reach.factors(state[1], tips[ids], rotations)
        # Unchecked candidates remain available: a failed local IK is not proof of impossibility.
        g['score'][free] -= self.reach_weight
        g['score'][ids] += self.reach_weight * factors
        self.t_pub.setdefault('reach rank', []).append(1000 * (time.monotonic() - started))
        return free

    def rl_grasps(self, rgb, depth, K, region):
        """Graspnet-style candidates (camera frame) from the policy; its own time logged every 5 s (3/11: real time)."""
        t0 = time.monotonic()
        self._tm = [t0]
        self._pending_dump = None
        out = self._rl_grasps(rgb, depth, K, region)
        if out is not None:  # 4/11: only the frames where a grasp is chosen (the skipped cut frames took microseconds)
            self._t_rl.append(1000 * (time.monotonic() - t0))
        if self._pending_dump is not None:  # the diagnostic dump, outside the measured time
            self._dump(*self._pending_dump)
        if len(self._t_rl) >= 20:
            parts = ', '.join(f'{k} {np.median(v):.1f}' for k, v in self._parts.items())
            self.get_logger().info(f'rl_grasps {np.median(self._t_rl):.1f} ms median, {np.max(self._t_rl):.1f} max ({parts})')
            self._t_rl, self._parts = [], {}
        return out

    def _dump(self, obs, cv, A, acts, score, widths, up, R, t_cam):
        from rclpy.time import Time
        gt = {}
        st = getattr(self, '_stamp', None)
        for frame in ('grasp_sim_object', 'grasp_sim_hand'):
            try:
                tf = self.tf.lookup_transform(self.base_frame, frame, Time.from_msg(st) if st is not None else Time()).transform
                gt[frame] = np.array([tf.translation.x, tf.translation.y, tf.translation.z,
                                      tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z])
            except Exception:  # noqa: BLE001
                gt[frame] = np.full(7, np.nan)
        palm = self.palms[-1][1] if self.palms else np.full(3, np.nan)
        normal = self.normals[-1][1] if self.normals else np.full(3, np.nan)
        np.savez_compressed(os.path.join(self.dump_dir, f'd{self._ndump:06d}.npz'), obs=obs, cv=cv, A=A, acts=np.asarray(acts),
                            score=np.asarray(score if score is not None else []), widths=np.asarray(widths), up=up,
                            cam_R=R, cam_t=t_cam, palm=palm, normal=normal, obj=gt['grasp_sim_object'],
                            hand=gt['grasp_sim_hand'], held=self._held, offset=RL.OFFSET_M)

    def _frame_palm(self):
        """(time, palm, unit normal) nearest to the frame being processed, or None."""
        st = getattr(self, '_stamp', None)
        if st is None or not self.palms or not self.normals:
            return None
        t = st.sec + 1e-9 * st.nanosec
        tp, palm = min(list(self.palms), key=lambda x: abs(x[0] - t))
        tn, n = min(list(self.normals), key=lambda x: abs(x[0] - t))
        if abs(tp - t) > 0.1 or abs(tn - t) > 0.1:
            return None
        return t, np.asarray(palm, float), np.asarray(n, float) / max(np.linalg.norm(n), 1e-9)

    def _remember(self, pts):
        hp = self._frame_palm()
        if hp is None or len(pts) < 10:
            return
        self._fuse = [f for f in self._fuse if 0.0 <= hp[0] - f[0] <= self.fuse_s] + [(*hp, pts[::max(1, len(pts) // 400)])]

    def _fused(self, obj):
        """This frame's object points plus the remembered ones moved by the palm displacement (hand still enough: palm
        moved < fuse_max_palm_move_m, normal turned < fuse_max_turn_deg), on a 4 mm grid so no view outweighs another."""
        hp = self._frame_palm()
        if hp is None:
            return obj
        t, palm, n = hp
        old = [f[3] + (palm - f[1]) for f in self._fuse
               if 0.0 < t - f[0] <= self.fuse_s and np.linalg.norm(palm - f[1]) < self.fuse_move and f[2] @ n > self.fuse_turn]
        self._remember(obj)
        if not old:
            return obj
        allp = np.vstack([obj] + old)
        _, keep = np.unique(np.round(allp / 0.004).astype(np.int64), axis=0, return_index=True)
        self.fuse_stats = getattr(self, 'fuse_stats', 0) + 1
        return allp[np.sort(keep)]

    def _mark(self, name):
        t = time.monotonic()
        self._parts.setdefault(name, []).append(1000 * (t - self._tm[-1]))
        self._tm.append(t)

    def _rl_grasps(self, rgb, depth, K, region):
        if self._pose is None:
            return None
        R, t_cam = self._pose
        fx, fy, cx, cy = K
        # 4/11 night (real time): the box of the region with OpenCV instead of np.nonzero over the whole image
        r8 = region.view(np.uint8) if region.dtype == bool else (region > 0).astype(np.uint8)
        if cv2.countNonZero(r8) < 30:
            return None
        bu, bv, bw, bh = cv2.boundingRect(r8)
        vmin, vmax, umin, umax = bv, bv + bh - 1, bu, bu + bw - 1
        m = self.full_view_px  # 4/11 (the user): only frames that show the whole object; 76 % of the full-sim frames cut it
        now_m = time.monotonic()
        cut = m > 0 and (vmin < m or umin < m or vmax >= region.shape[0] - m or umax >= region.shape[1] - m)
        if not cut:
            self._cut_start = None
        else:
            if getattr(self, '_cut_start', None) is None or now_m - getattr(self, '_cut_last', 0.0) > 1.0:
                self._cut_start = now_m  # a new run of cut frames
            self._cut_last = now_m
            if self.cut_fallback_s > 0.0 and now_m - self._cut_start > self.cut_fallback_s:
                # cut_fallback_s (4/11 night, option, off by default): a long object (screwdriver) never fits the D405 at the
                # view distance (full sim: ~500 cut frames per trial, no grasp); after cut_fallback_s of cut frames only, the
                # frame decides, with the remembered points of the other views when fuse_s > 0
                cut = False
                self.cut_decided = getattr(self, 'cut_decided', 0) + 1
        if cut:
            self.cut_frames = getattr(self, 'cut_frames', 0) + 1
            if self.fuse_s > 0.0:  # a cut frame: its object points only feed the memory
                vv, uu = np.nonzero(region[::3, ::3])
                vv, uu = 3 * vv, 3 * uu
                z = depth[vv, uu]
                ok = z > 0.07
                Pc = np.column_stack([(uu[ok] - cx) * z[ok] / fx, (vv[ok] - cy) * z[ok] / fy, z[ok]]) @ R.T + t_cam
                skel = getattr(self, '_skeleton_now', None)
                if skel is not None and self.finger_cut and len(Pc):
                    Pc = Pc[HG.seg_dist(Pc, *skel).min(1) >= HG.BONE_R + 0.005]
                self._remember(Pc)
            return None
        # object and the depth around it (bounding box of the region + the context radius at the object's depth)
        dz, rz = depth[vmin:vmax + 1:2, umin:umax + 1:2], region[vmin:vmax + 1:2, umin:umax + 1:2]
        zr = dz[rz & (dz > 0.07)]
        if not len(zr):
            return None
        z_obj = np.median(zr)
        pad = int(RL.CONTEXT_M * fx / max(z_obj, 0.1))
        v0, v1 = max(0, vmin - pad), min(depth.shape[0], vmax + pad)
        u0, u1 = max(0, umin - pad), min(depth.shape[1], umax + pad)
        vv, uu = np.mgrid[v0:v1:2, u0:u1:2]
        z = depth[vv, uu]
        ok = z > 0.07
        vv, uu, z = vv[ok], uu[ok], z[ok]
        P = np.column_stack([(uu - cx) * z / fx, (vv - cy) * z / fy, z]) @ R.T + t_cam
        in_obj = region[vv, uu]
        skel = getattr(self, '_skeleton_now', None)
        if skel is not None and self.finger_cut and in_obj.any():
            # the filled outline closes over the fingers holding the object (hammer: the object cloud 8.6 cm wide instead of
            # 3.3, the grasp on the fist, full sim 4/11): object pixels within a finger's radius + 5 mm of a bone are hand
            idx = np.flatnonzero(in_obj)
            on_bone = HG.seg_dist(P[idx], *skel).min(1) < HG.BONE_R + 0.005
            in_obj[idx[on_bone]] = False
        if in_obj.sum() < 10:
            return None
        self._mark('cloud')
        obj, ctx = P[in_obj], RL.context_points(P[in_obj], P[~in_obj])
        if self.fuse_s > 0.0:
            obj = self._fused(obj)
        self._mark('context')
        obs, cv, A = RL.observation(obj, ctx, self.rng)
        with torch.no_grad():
            if self.multimodal:
                props = self.net.proposals(torch.as_tensor(obs[None]))[0].numpy()
                props[:, :3] *= self.policy_offset / RL.OFFSET_M  # the offset range the policy was trained on
                mu = props[0]
                acts = list(RL.candidates(props, self.rng, self.n_candidates)) if self.gq is not None else list(props)
            else:
                mu, log_std, _ = self.net(torch.as_tensor(obs[None]))
                mu, std = mu[0].numpy(), log_std[0].exp().numpy()
                acts = [mu] + [mu + std * self.rng.standard_normal(RL.ACT_DIM) for _ in range(self.n_samples)]
        self._mark('policy')
        kinds = ['policy'] * len(acts)  # where each candidate comes from (10/11: share of the choices per generator, logged)
        palm = self.normals[-1][1] if self.normals else None
        up = self.palm_rule and RL.palm_up(palm) and bool(self.palms)
        if up:
            n = palm / np.linalg.norm(palm)
            palm_z = float((self.palms[-1][1] + HP.SKIN_M * n)[2])
            acts = np.asarray(acts)
            pc, keep = list(RL.palm_candidates(cv, A, palm_z)), RL.palm_approach_ok_batch(RL.grasp_poses(acts, cv, A)[1])
            acts, kinds = pc + list(acts[keep]), ['palm'] * len(pc) + ['policy'] * int(np.sum(keep))
            if self.palm_v2:
                p2 = list(RL.palm_candidates2(obs, cv, A, palm_z))
                acts, kinds = p2 + acts, ['palm'] * len(p2) + kinds
        hand = self._hand(ctx) if self._hc is not None else None
        if self.h2r:
            acts, kinds = self._hc.h2r_candidates(obs, cv, A, hand, RL, up, acts, self.h2r, kinds)
        rim = (RL.rim_candidates2 if self.rim_v2 else RL.rim_candidates)(obs, cv, A) if self.rim else []
        extra = [RL.prim_candidates(obs, cv, A) if self.prim else [], RL.wall_candidates(obs, cv, A) if self.wall_v2 else [], rim]
        n_rim = 0
        for e, kind in zip(extra, ('slice', 'wall', 'rim')):
            if len(e):
                ok_e = list(e[RL.palm_approach_ok_batch(RL.grasp_poses(e, cv, A)[1])]) if up else list(e)
                acts, kinds = ok_e + list(acts), [kind] * len(ok_e) + kinds
                n_rim = len(ok_e) if e is rim else 0  # the rim candidates come last: the first n_rim of acts
        if self.extra is not None:
            try:
                g = self.extra(rgb, depth, K, region)
            except Exception as error:  # noqa: BLE001  (a net failing on a frame: the policy's candidates only)
                g = None
                self.get_logger().warn(f'extra backend: {type(error).__name__}: {error}', throttle_duration_sec=5.0)
            if g is not None and len(g['score']):
                top = np.argsort(-np.asarray(g['score']))[:self.extra_top]
                ap = g['R'][top][:, :, 0] @ R.T                     # approach, base
                yc = g['R'][top][:, :, 1] @ R.T                     # closing, base
                tcp = (g['t'][top] + g['depth'][top][:, None] * g['R'][top][:, :, 0]) @ R.T + t_cam
                Rb = np.stack([np.cross(yc, ap), yc, ap], 2)        # the policy's frame: z approach, y closing
                ex = RL.action_of_batch(tcp, Rb, cv, A)
                if up and len(ex):
                    ex = ex[RL.palm_approach_ok_batch(RL.grasp_poses(ex, cv, A)[1])]
                if len(ex):
                    acts, kinds = list(acts) + list(ex), list(kinds) + ['net'] * len(ex)
            self._mark('extra net')
        if 'recentre' in self.h2r and len(acts):   # the bench's order: on the whole list, the changed ones appended
            ra = self._hc.refine_actions(obs, cv, A, np.asarray(acts), RL)
            acts, kinds = list(acts) + list(ra), list(kinds) + ['recentre'] * len(ra)
        self._mark('candidates')
        t_i_mem0, t_n_mem, t_fp = len(acts), 0, None
        if self.tmem is not None:   # 7/12: the remembered grasps of the last frames join this frame's candidates
            t_fp = self._frame_palm()
            ma = self.tmem.candidates(None if t_fp is None else t_fp[1], cv, A, RL,
                                      t_fp[0] if t_fp is not None else time.monotonic())
            if len(ma):
                acts, kinds = list(acts) + list(ma), list(kinds) + ['memory'] * len(ma)
                t_n_mem = len(ma)
        gq_score = None
        if self.gq is None:
            widths = [RL.grasp_width(obs, a, self.max_width) for a in acts]
        else:
            # all candidates at once on the GPU (RL.score_batch): openings, gripper-frame points, evaluator (3/11: real time)
            if self.gq5:
                pr_rel = n_rel = None
                if self.palms and self.normals:
                    n_b = self.normals[-1][1] / np.linalg.norm(self.normals[-1][1])
                    pr_rel, n_rel = (self.palms[-1][1] + HP.SKIN_M * n_b - cv) @ A, n_b @ A
                obs_e = obs   # 5/12: the evaluator's observation (+ the 21 hand points, + the palm -> object axis)
                if hand is not None and self.gq5_kp:
                    obs_e = self._hc.kp_obs(obs_e, hand, cv, A)
                if hand is not None and self.gq5_vec:
                    obs_e = self._hc.vec_obs(obs_e, hand, cv, A, RL)
                if self.gq5_graph is not None:
                    sb = lambda cands: self.gq5_graph(obs_e, cands, pr_rel, n_rel)
                else:
                    sb = lambda cands: RL.score_batch5(obs_e, cands, self.gq5, self.gq5_dev, self.max_width, pr_rel, n_rel)[:2]
            else:
                sb = lambda cands: RL.score_batch(obs, cands, self.gq, self.gq_dev, self.max_width)
            if os.environ.get('GRASP_SIM_FEASIBLE', '0') == '1':   # 10/12: GRASP_SIM_FEASIBLE=0: off (A/B)
                # 10/12/2026 (the user: "look for the grasps that are feasible with the camera there too"): every candidate the evaluator
                # scores, the CEM's too, is checked against the whole cloud (object + hand + context, base frame) for the Franka Hand's
                # body and the D405 + mount (HG.HAND_BOX / CAM_BOX, TCP frame; the camera in either of the two symmetric headings):
                # an infeasible one scores 0, so the search refines among the feasible grasps only
                Pf = HG.voxels(P[::2]) if len(P) > 6000 else HG.voxels(P)
                sb_e = sb
                def sb(cands, _sb=sb_e, _P=Pf):
                    w_, q_ = _sb(cands)
                    q_ = np.asarray(q_, dtype=np.float64).copy()
                    if len(cands):
                        bad = ~feasible_tcp(_P, *RL.grasp_poses(np.asarray(cands), cv, A))
                        q_[bad] = 0.0
                        self.stats['infeasible scored 0'] = self.stats.get('infeasible scored 0', 0) + int(bad.sum())
                    return w_, q_
            widths, gq_score = sb(acts)
            widths = list(widths)
            if len(kinds) != len(acts):
                kinds = ['?'] * len(acts)
            for _ in range(self.cem_iters):  # cross-entropy refinement on the evaluator (QT-Opt, Kalashnikov et al. 2018)
                order = np.argsort(-gq_score)
                if self.cem_families > 1:
                    # cem_families (4/11 night, Codex proposal 5): one elite set per approach family (approach axes within 45 deg
                    # of the family's best), the same total samples: no mean of grasps from opposite sides of the object
                    top = order[:24]
                    ap = RL.grasp_poses(np.asarray([acts[j] for j in top]), cv, A)[1][:, :, 2]
                    fams, free = [], np.ones(len(top), bool)
                    while free.any() and len(fams) < self.cem_families:
                        k = np.flatnonzero(free)[0]
                        member = free & (ap @ ap[k] > np.cos(np.radians(45.0)))
                        fams.append(top[member][:8])
                        free &= ~member
                    fams = [f for f in fams if len(f) >= 2] or [order[:8]]
                    per = max(1, self.cem_n // len(fams))
                    new_kinds = [kinds[f[0]] for f in fams for _ in range(per)]
                    new = np.vstack([np.clip(np.mean([acts[j] for j in f], 0) + np.maximum(np.std([acts[j] for j in f], 0), 0.04)
                                             * self.rng.standard_normal((per, RL.ACT_DIM)), -1, 1) for f in fams])
                else:
                    el = np.array([acts[j] for j in order[:8]])
                    new = np.clip(el.mean(0) + np.maximum(el.std(0), 0.04) * self.rng.standard_normal((self.cem_n, RL.ACT_DIM)), -1, 1)
                    new_kinds = [kinds[order[0]]] * len(new)
                if up:
                    keep = RL.palm_approach_ok_batch(RL.grasp_poses(new, cv, A)[1])
                    new, new_kinds = new[keep], [k for k, ok in zip(new_kinds, keep) if ok]
                    if not len(new):
                        break
                nw, nq = sb(new)
                acts, widths = list(acts) + list(new), widths + list(nw)
                kinds = kinds + ['cem ' + k.replace('cem ', '') for k in new_kinds]
                gq_score = np.r_[gq_score, nq]
            if self.robust_top_k > 0 and self.robust_samples > 0:
                # Re-score the same grasps under small pose errors; do not execute the perturbed poses.
                from scipy.spatial.transform import Rotation
                ids = np.argsort(-gq_score)[:self.robust_top_k]
                selected = np.asarray(acts)[ids]
                p_test, r_test = RL.grasp_poses(selected, cv, A)
                p_test = np.repeat(p_test, self.robust_samples, axis=0)
                r_test = np.repeat(r_test, self.robust_samples, axis=0)
                p_test += self._robust_rng.normal(0, self.robust_pos_m, p_test.shape)
                delta = Rotation.from_rotvec(self._robust_rng.normal(
                    0, np.radians(self.robust_angle_deg), (len(r_test), 3))).as_matrix()
                test = RL.action_of_batch(p_test, delta @ r_test, cv, A)
                _, perturbed = sb(test)
                reconstructed, _ = RL.grasp_poses(test, cv, A)
                # action_of_batch clips at the proposal workspace: do not mistake a clipped
                # perturbation for the requested pose error outside that workspace.
                perturbed = np.asarray(perturbed).copy()
                perturbed[np.linalg.norm(reconstructed - p_test, axis=1) > 0.001] = 0.0
                lower = np.quantile(perturbed.reshape(len(ids), self.robust_samples), 0.2, axis=1)
                # Unchecked grasps cannot win merely by escaping the robustness penalty.
                gq_score = np.asarray(gq_score).copy()
                gq_score[:] *= 0.5
                gq_score[ids] = np.minimum(gq_score[ids] * 2.0, lower)
            if self.rim_bonus > 0.0 and n_rim:
                gq_score = np.asarray(gq_score, dtype=np.float64).copy()
                gq_score[:n_rim] += self.rim_bonus * (gq_score[:n_rim] >= self.rim_min_score)
            if self.top_bonus > 0.0:  # the user's preference for grasps from above, a tie-break (the published score keeps it)
                gq_score = gq_score + self.top_bonus * (RL.grasp_poses(np.asarray(acts), cv, A)[1][:, :, 2] @ -RL.Z > 0.7)
            if self.centre_bonus > 0.0:
                # 11/11: full-sim hand-overs dropped after a well-scored grasp were taken far from the object's middle (the cap
                # of a lying bottle, one end of a toy): the object turns in the pads when the giver lets go. A tie-break as
                # top_bonus: up to centre_bonus for a grasp whose axis passes through the centroid of the seen points, none
                # from 6 cm.
                pts = obs[:RL.N_OBJ][obs[:RL.N_OBJ, 3] > 0, :3] / 10.0
                if len(pts) >= 5:
                    p_o, R_o = RL.grasp_poses(np.asarray(acts), np.zeros(3), np.eye(3))
                    v = pts.mean(0) - p_o
                    off = np.linalg.norm(v - (v * R_o[:, :, 2]).sum(1, keepdims=True) * R_o[:, :, 2], axis=1)
                    gq_score = gq_score + self.centre_bonus * (1.0 - np.minimum(off, 0.06) / 0.06) - self.centre_bonus * self.centre_penalty
            if self.tmem is not None:   # 7/12: consensus of the remembered grasps, 3-view lock, graded hand margin
                gq_score = self.tmem.update(gq_score, t_i_mem0, t_n_mem, acts, cv, A, RL,
                                            None if t_fp is None else t_fp[1], t_fp[0] if t_fp is not None else time.monotonic(),
                                            hand)
            if self.min_quality > 0.0:
                good = gq_score >= self.min_quality
                if not good.any():
                    self.get_logger().info(f'no grasp published: best evaluator score {gq_score.max():.2f} < '
                                           f'{self.min_quality:.2f}', throttle_duration_sec=1.0)
                    return None
                acts, widths, gq_score = [a for a, k in zip(acts, good) if k], [w for w, k in zip(widths, good) if k], gq_score[good]
                kinds = [c for c, k in zip(kinds, good) if k]
        if os.environ.get('RL_POSE_DEBUG') == '1':  # what the policy saw and chose (full-simulation diagnosis)
            p0, R0 = RL.grasp_pose(mu, cv, A)
            palm = self.normals[-1][1] if self.normals else None
            ang = (float(np.degrees(np.arccos(np.clip(R0[:, 2] @ -palm / np.linalg.norm(palm), -1, 1))))
                   if palm is not None else None)
            self.get_logger().info(f'RL obs: {len(obj)} object / {len(ctx)} context points, extent '
                                   f'{np.round(np.ptp(obj, 0) * 100, 1).tolist()} cm, ctx extent {np.round(np.ptp(ctx, 0) * 100, 1).tolist() if len(ctx) else None} cm; '
                                   f'mean action {np.round(mu, 2).tolist()}, approach {np.round(R0[:, 2], 2).tolist()}, '
                                   f'angle to -palm {ang} deg', throttle_duration_sec=1.0)
        self._mark('evaluator+cem')
        now = self.get_clock().now().nanoseconds * 1e-9
        self._rejected = [r for r in self._rejected if now - r[0] <= self.reject_s]
        # all candidates at once (4/11: the loop over ~100 candidates cost 12-24 ms per frame)
        acts = np.asarray(acts)
        pw, Rw = RL.grasp_poses(acts, cv, A)
        pw = pw - self.overshoot * Rw[:, :, 2]
        score = (np.asarray(gq_score, dtype=np.float64) if gq_score is not None
                 else 1.0 - 0.5 * np.arange(len(acts)) / len(acts))  # evaluator, else the order
        for _, tip, zr in self._rejected:
            near = (np.linalg.norm(pw - tip, axis=1) < HP.REJECT_M) & (Rw[:, :, 2] @ zr > np.cos(np.radians(HP.REJECT_DEG)))
            score = np.where(near, score * 0.01, score)
        x_c, y_c = Rw[:, :, 2] @ R, Rw[:, :, 1] @ R  # R.T @ v for every row: graspnet x approach, y closing
        rows = {'R': np.stack([x_c, y_c, np.cross(x_c, y_c)], 2), 't': (pw - t_cam) @ R - DEPTH0 * x_c,
                'width': np.asarray(widths), 'depth': np.full(len(acts), DEPTH0), 'height': np.full(len(acts), 0.02),
                'score': score}
        if self.pub_extent is not None:
            rows['idx'] = np.arange(len(acts))
            self._ext_ctx = (obs, acts)
        self._mark('rows')
        if len(kinds) == len(score):  # the evaluator's first choice, before the hand checks of publish()
            k = kinds[int(np.argmax(score))]
            self._kind_n[k] = self._kind_n.get(k, 0) + 1
            if now - self._kind_t > 10.0:
                self._kind_t = now
                self.get_logger().info('first choice by origin: ' + ', '.join(f'{a} {b}' for a, b in sorted(self._kind_n.items())))
        if self.dump_dir:
            self._ndump += 1
            if self._ndump % self.dump_every == 0:
                self._pending_dump = (obs, cv, A, acts, gq_score, widths, up, R, t_cam)
        return {k: np.asarray(val, dtype=np.float64 if k == 'R' else np.float32) for k, val in rows.items()}

    def _hand(self, ctx):
        """5/12: the tracker's hand for the hand-aware candidates: the D405 skeleton's 21 points of this frame, the tracker's
        palm point and normal, the distance from the bones and from the depth points within 3 cm of them (the seen skin)."""
        kp = getattr(self, '_kp_now', None)
        if kp is None or not np.isfinite(kp).all(1).any():
            return None
        normal = self.normals[-1][1] if self.normals else None
        kp_ok = kp[np.isfinite(kp).all(1)]
        palm_p = self.palms[-1][1] if self.palms else kp_ok.mean(0)
        surf = None
        if len(ctx):
            from scipy.spatial import cKDTree
            near = cKDTree(kp_ok).query(ctx)[0] < 0.03
            surf = ctx[near]
        return self._hc.Hand.from_skeleton(kp, palm_p, normal, surf)

    def _deepen(self, g, points, region):
        """g (graspnet frame: x approach, y closing, z height; camera frame) + deeper copies (see deepen_m)."""
        obj = points[region]
        obj = obj[::max(1, len(obj) // 1200)]
        n = len(g['score'])
        if len(obj) < 20 or n == 0:
            return g
        Q = np.matmul(obj[None] - g['t'][:, None], g['R'])  # (n, m, 3) object points in each grasp frame
        slab = (np.abs(Q[..., 1]) < 0.5 * g['width'][:, None]) & (np.abs(Q[..., 2]) < 0.01)
        xf = np.where(slab, Q[..., 0], np.inf).min(1)  # the first object surface between the pads along the approach
        pad = 0.0185  # pad centre behind the TCP (Franka hand)
        extra = np.clip(xf + self.deepen_m + pad - g['depth'], 0.0, self.deepen_max_m)
        sel = np.isfinite(xf) & (slab.sum(1) >= 5) & (extra > 0.003)
        if not sel.any():
            return g
        out = {}
        for k, v in g.items():
            if isinstance(v, np.ndarray) and v.shape[:1] == (n,):
                add = v[sel].copy()
                if k == 'depth':
                    add = add + extra[sel]
                elif k == 'score':
                    add = add * 1.0005 + 1e-6  # the deeper copy first, the same order otherwise
                out[k] = np.concatenate([v, add])
            else:
                out[k] = v
        self.deep_n = getattr(self, 'deep_n', 0) + int(sel.sum())
        return out

    def publish(self, depth_msg, pose, g, *rest):
        """The node's checks only (no preference weights); the smaller hand margin for an object on an upturned palm."""
        if self.deepen_m > 0.0 and len(rest) >= 4:
            g = self._deepen(g, rest[2], rest[3])  # rest: hand, hand_surface, points, region, ...
        t = HG.stamp(depth_msg)
        palm = min(list(self.normals), key=lambda n: abs(n[0] - t), default=None)
        up = palm is not None and abs(t - palm[0]) <= self.palm_max_age_s and self.palm_up(palm[1])
        gap, clear = HG.HAND_GAP, (self.clearance, self.finger_clearance)
        open_w = getattr(self, 'check_open_w', 0.0)
        if up:
            # 10/12/2026: an object lying on a palm turned up: the fingers come down beside it over the palm (the palm rule's own
            # margin), the open-hand check (check_open_w, for the fingers wrapped round an object) would refuse every grasp from above
            self.check_open_w = 0.0
            HG.HAND_GAP = RL.PALM_GAP if self.palm_rule else HP.PALM_UP_GAP  # 5 mm from the skin ~ bone radius + 5 mm
            self.clearance, self.finger_clearance = HP.PALM_UP_LM, HP.PALM_UP_SURFACE
        HG.HAND_GAP += self.extra_gap
        self.best_pick = None
        try:
            return HG.GraspPoseNode.publish(self, depth_msg, pose, g, *rest)
        finally:
            HG.HAND_GAP = gap
            self.check_open_w = open_w
            self.clearance, self.finger_clearance = clear
            pick, ctx = self.best_pick, getattr(self, '_ext_ctx', None)
            if self.pub_extent is not None and pick is not None and ctx is not None and pick[1] < len(ctx[1]):
                # 11/11: what the fingers should close on for the grasp just published (tip in base, extent [m]): the
                # executor compares it with what they did close on (weak_extent_ratio)
                e = RL.grasp_extent(ctx[0], ctx[1][pick[1]])
                if np.isfinite(e):
                    self.pub_extent.publish(Float32MultiArray(data=[float(v) for v in pick[0]] + [e]))


def main(args=None):
    if len(sys.argv) < 2 or sys.argv[1] != 'pose':
        HG.main(args)
        return
    rclpy.init(args=args)
    if os.environ.get('POSE_LOCAL_BETWEEN', '1') == '1':
        HG.between_fingers = HP.between_fingers_local
    node = RLPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
