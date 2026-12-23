#!/usr/bin/env python3
"""FR3 grasp pose node (the one that runs, configuration in config/grasp_fr3_finale.sh).

Flow of one cycle (grasp_pose_base.step calls the backend rl_grasps, here):
  1. the object's points: the D405 depth inside the object outline, cleaned with the D405 hands mask and the colour (Lab), the side
     points of the D455 for its height, kept over time on the object (rules_track) for at most the views window;
  2. the candidates: the rules of the user's labels (franka_experiments/utils/grasp_rules.py: from above / standing -> side / oblique last,
     clear of the hand) and the policy's proposals (utils/rl_grasp.py, policy mm9);
  3. the vote: the evaluator gq5d7 (P(held) and P(contact with the hand)) vetoes the candidates under rules_min_score; temporal lock
     keeps the chosen grasp across cycles (temporal_lockn / temporal_lock);
  4. the checks of the base node (hand skeleton and surface, object between the fingers, D405 points, gripper body) and the publishing.
Grasps the brain could not reach (/handover/grasp_rejected) are ranked last for reject_s.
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

import grasp_pose_base as HG
import grasp_pose_prior as HP
from franka_experiments.utils import rl_grasp as RL

MODELS = '/ros2_ws/src/franka_experiments/models/rl_grasp'
POLICY = os.path.join(MODELS, 'policy_mm6.pt')  # defaults: the best configuration (4/11, full sim 38/55)
def feasible_tcp(P, p, R, bounds):
    """10/12/2026: per grasp (Franka TCP p, R: z approach, y closing), True when neither the Franka Hand's body nor the D405 + mount
    (in one of the two symmetric headings) has cloud points P (base) inside its box (TCP frame; HG constants, + margins)."""
    q = np.einsum('nmk,nkj->nmj', P[None] - p[:, None], R)          # points in each TCP frame: x, y closing, z approach
    x, y, z = q[..., 0], q[..., 1], q[..., 2]
    m = HG.HAND_MARGIN
    body = ((np.abs(x) < HG.HAND_BOX_Z[1] + m) & (np.abs(y) < HG.HAND_BOX_Y[1] + m)
            & (z > HG.HAND_BOX_X[0] - m) & (z < HG.HAND_BOX_X[1] + m)).sum(1) >= HG.CAM_MIN_PTS   # 10/12 15:40: the measured hull
    def cam(sg):
        return HG.camera_collision(sg * x, sg * y, z, bounds)
    return ~body & ~(cam(1.0) & cam(-1.0))


DEPTH0 = 0.02  # graspnet depth of the candidates: the published pose is t + depth * approach = the TCP


class RLPoseNode(HP.PriorPoseNode):
    def __init__(self):
        super().__init__()
        self._setup_policy()
        self.backend = self.rl_grasps
        # the cycle: in the node's tick in the twin lockstep (grasp_pose_base._ls_tick), else a worker and a selector thread
        self.job, self.job_ready = None, threading.Event()
        if getattr(self, 'lockstep', False):
            self.create_timer(0.001, self._ls_tick)
        else:
            threading.Thread(target=self.worker, daemon=True).start()
            threading.Thread(target=self.selector, daemon=True).start()
        self.get_logger().info(f'grasp backend: RL policy ({"multimodal" if self.multimodal else "unimodal"}, '
                               f'{"evaluator, " + str(self.n_candidates) + " candidates" if self.gq5 or self.gq is not None else "no evaluator"})')

    def _setup_policy(self):
        """Parameters and networks of the policy (shared with the hybrid node)."""
        par = lambda n, v: self.declare_parameter(n, v).value
        self.n_samples = int(par('n_samples', 15))
        # extra_backend (14/11/2026, the user: "a net of the literature, with a filter, real time"): the grasps of a literature net
        # (.hand_tmp/extnets/tools/<name>_backend.py, e.g. rngnet, graspgen) join the policy's candidates, converted to its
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
        # 19/12 anticipation (twin, opt-in): a second policy trained on the twin to predict, from the views of the moving hand,
        # the grasp that the rules will choose once it settles (.hand_tmp/antic/antic_train.py). With rules_wait, its best
        # proposals are scored and published while the hand moves, so that the arm turns and moves over the grasp before the
        # rules decide; the brain still descends only on a still hand. '' = off (as before)
        self.antic_net, ap_ = None, str(par('policy_antic_path', ''))
        if ap_:
            sa_ = torch.load(ap_, map_location='cpu')
            self.antic_net = RL.MMPolicy(k=sa_['score.2.weight'].shape[0])
            self.antic_net.load_state_dict(sa_)
            self.antic_net.eval()
        self.antic_k = int(par('policy_antic_k', 4))
        # 20/12: rules_policy_fill ('', 'antic', 'base', 'both'): once the rules have decided, the policy's grasps follow theirs in
        # the same list (rules first, never reordered): the same live checks and evaluator gate; a policy grasp is published only
        # when every rule grasp is rejected (the flat objects on the palm: rules decided, every pose rejected, the arm never went)
        self.policy_fill, self.policy_fill_k = str(par('rules_policy_fill', '')), int(par('rules_policy_fill_k', 12))
        # 20/12: rules_policy_fill_after_s > 0: the fill only once the rules' grasps have all been rejected (nothing published) for
        # that long with the palm within policy_antic_zone_m (the flat objects on the palm), never on a brief rejection
        self.policy_fill_after = float(par('rules_policy_fill_after_s', 0.0))
        self._fill_wait = None
        # 20/12: policy_antic_after_s > 0: the anticipated grasps are published only once the rules have stayed undecided that long
        # with the palm within policy_antic_zone_m of where the wait began (a hand swaying in the offer, e.g. the left cup); before,
        # and on every offer the rules settle in time, the node behaves as without the policy (the arm is not moved by it)
        self.antic_after_s, self.antic_zone_m = float(par('policy_antic_after_s', 0.0)), float(par('policy_antic_zone_m', 0.08))
        self._antic_wait = None
        # 19/12: rules_antic_prior > 0: when the rules decide, the trained policy (learned from the rule grasps that held the object
        # without touching the hand) votes among their first rules_antic_top grasps: if the first disagrees with every proposal
        # (distance in units of 2 cm and 15 deg > rules_antic_prior) and another of them agrees (<= 1), that one goes first
        self.rules_antic_prior, self.rules_antic_top = float(par('rules_antic_prior', 0.0)), int(par('rules_antic_top', 4))
        self._antic_seen = None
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
        # 11/12/2026 (lockstep twin, can diagnosis D37: 206 of 295 frames had the can's top rim nearer the D405 than its 7 cm minimum
        # range at the standoff: the top and the upper wall missing from the cloud (2 % of the points in the upper half), the best
        # grasp 2.1 cm off the can's axis (p75 3.4), the fingers on the rim; frames with the rim >= 7 cm: 1.3-1.4 cm. The bench looks
        # from 20 cm): a frame with more than max_close_frac of the object mask without depth (<= 7 cm) does not choose; the last
        # grasp goes on being republished, moved with the hand (propagate_s). Only while that grasp is younger than 0.8 propagate_s
        # (never no grasp at all). 0 = off
        self.max_close_frac = float(par('max_close_frac', 0.0))
        # 11/12/2026 01:55 (D40: max_close_frac never fired, 0 frames: the near part is not in the mask at all, occluded by the
        # fingers / too near; dumps: the frames without the can's upper half had the object's median depth 8.3-8.8 cm, the good ones
        # 11-17.6): a frame whose object median depth is under min_obj_depth_m does not choose either (same age guard); 0 = off
        self.min_obj_depth = float(par('min_obj_depth_m', 0.0))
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
        # 11/12/2026 (the user, watching a failed can in the twin: "the gripper bumps the can, it would fall; offered this high it
        # could take it from the side, from the robot's side: the opening is enough"): on an upturned palm the rule above lets only
        # top-down (20 deg) or flat approaches through, and the policy never outputs flat ones (elevation >= 30 deg): the only flat
        # ones were RL.palm_candidates at the palm's height (on the person's palm, rejected by the hand checks). side_v2: flat
        # candidates from the robot's side (azimuth side_az_deg about the base -> object direction, tilted 0 / 10 deg down), at
        # 2.5 / 4 cm under the object's top, for objects taller than side_min_h_m over the palm and narrower than the open gripper
        self.side_v2 = bool(par('side_v2', False))
        self.side_az = [float(v) for v in str(par('side_az_deg', '-30,-15,0,15,30')).split(',')]
        self.side_min_h = float(par('side_min_h_m', 0.06))
        self.side_bonus, self.side_min_score = float(par('side_bonus', 0.0)), float(par('side_min_score', 0.2))
        self.side_only = bool(par('side_only', False))
        # 11/12 (the user: "grasps are simple: from above and from the side are the defaults; only if none is found, oblique"):
        # canon_min_score >= 0: when a canonical approach (within canon_deg of the vertical from above, or of the horizontal)
        # scores >= it, the oblique ones are capped just under the best canonical one (they stay as the fallback, behind it);
        # the H2R bench's methods.py canon=<s>. -1 = off
        self.canon_min, self.canon_deg = float(par('canon_min_score', -1.0)), float(par('canon_deg', 20.0))
        # tier_rule (11/12 evening, the user's rule, rl_grasp.grasp_tiers, the same as the bench's shape=1): with canon_min_score,
        # the object standing on the hand -> from the side first, otherwise A1 (from above, fingers on the short sides) first,
        # then the other canonical ones, the oblique last; each tier capped just under the best of the tier before it
        self.tier_rule = bool(par('tier_rule', False))
        # rules_mode (11/12 night, the user: "the evaluator only scores the grasps; at the high level the rules decide the kind of grasp
        # and how the robot gets there, with the real tracker and mask"): the grasps of franka_experiments/utils/grasp_rules.py on
        # what the cameras give (the D405's object points fused over fuse_s, the tracker's skeleton as the hand + the depth points
        # near it), at most every once (rules_settle_s, rules_redo_m; moved with the palm); their rules_k best are the only candidates;
        # the evaluator scores them; the first in the rules' order scored >= rules_min_score wins
        self.rules_mode = bool(par('rules_mode', False))
        if self.rules_mode and not self.gq5:
            raise RuntimeError(f'Rules require a GQ5 evaluator, check gq5_dir: {gq5_dir}')
        self.rules_wait = bool(par('rules_wait', False))
        self.rules_side_policy_delay = float(par('rules_side_policy_delay_s', -1.0))
        # 19/12 (the user: the policy must count, also at a standstill): rules_mix keeps the policy's candidates beside the rules'.
        # While the hand moves (rules_wait), the policy and its geometric families are scored at every frame and only remembered
        # (TemporalMemory, palm-relative); once the rules decide, those remembered grasps and this frame's proposals join the
        # rules' candidates, all rescored on the current view, and one of them takes the lead only if its evaluator score beats
        # the best accepted rule by rules_mix_delta (rules_mix_keep less for the one that led on the previous frame); when the
        # rules find no grasp on a settled hand, the policy's candidates are published under the same live checks. Off: as before
        self.rules_mix = bool(par('rules_mix', False))
        self.rules_mix_delta, self.rules_mix_keep = float(par('rules_mix_delta', 0.15)), float(par('rules_mix_keep', 0.05))
        self._mix_last, self._mix_silent, self._rules_settled_t = None, False, None
        # 19/12 (anticipation data, twin only): GRASP_SIM_ANTIC_DUMP=dir records, while the hand moves, what the policy sees
        # (obs, cv, A, palm) over the last 3 s and, when the rules decide, their grasps with the palm of the decision: the
        # policy learns from partial views the grasp that the rules will choose on the settled hand. Off when unset
        self.antic_dir = os.environ.get('GRASP_SIM_ANTIC_DUMP', '')
        # 23/12 (diagnosis, twin only, never a candidate): GRASP_SIM_ORACLE_CLOUD=1 gives the rules the TRUE surface and motion of the held
        # object: what is left failing is not perception
        self.oracle = None
        if os.environ.get('GRASP_SIM_ORACLE_CLOUD', '') == '1':
            self._oracle_start()
        self._antic_buf, self._antic_done, self._antic_n = [], None, 0
        # 23/12 (twin only, unset = off): every view's own object points, to measure offline how well the last views before the descent
        # give the object's middle; the published grasps and the true object are in the twin's perc_*.npz, on the same clock
        self.frame_dump = os.environ.get('GRASP_SIM_FRAME_DUMP', '')
        if self.frame_dump:
            os.makedirs(os.path.dirname(self.frame_dump), exist_ok=True)
            open(self.frame_dump, 'wb').close()
        if self.antic_dir:
            os.makedirs(self.antic_dir, exist_ok=True)
        self.rules_keep_published = bool(par('rules_keep_published', False))
        # 22/12 (twin, box on the palm: the gripper 0.3 cm from the standoff, then the evaluator's score of the same grasp fell from
        # over 0.30 to 0.10 and 'grasp old' until the window closed; 10 of 23 failures, 13 of 79 successes): the published grasp is
        # dropped by the evaluator only under this score. The live checks with the hand and the object follow unchanged. 0 = as before
        self.rules_keep_min = float(par('rules_keep_min_score', 0.0))
        self.rules_quality_w = float(par('rules_quality_w', 0.0))
        self.rules_motion_w = float(par('rules_motion_w', 0.0))
        self.rules_rim_reserve = float(par('rules_rim_reserve_m', 0.0))
        self.rules_rim_lean = float(par('rules_rim_lean_deg', 0.0))
        self.rules_lift_margin = float(par('rules_lift_margin_m', 0.0))
        self.rules_path_margin = float(par('rules_path_margin_m', 0.0))
        if not np.isfinite(self.rules_path_margin) or self.rules_path_margin < 0.:
            raise ValueError('rules_path_margin_m must be finite and nonnegative')
        self.rules_closing_margin = float(par('rules_closing_margin_m', 0.0))
        # 23/12 (twin, cards held in the fingers: 56, 67 and 111 N on the hand, a finger of the giver between the jaw and the deck; on the palm the
        # same check would refuse half of the first grasps, whose tips pass just over it): only with the palm's normal under this (0.6 = not up)
        self.rules_closing_nz = float(par('rules_closing_nz', 2.0))
        self.rules_flat_tilt = float(par('rules_flat_tilt_deg', 0.0))
        # 19/12: a flat object on a far palm (70 cm) is reachable only steeper than rules_flat_tilt_deg: then, and only then,
        # approaches from the robot's side up to this tilt (0 = off)
        self.rules_flat_far = float(par('rules_flat_far_deg', 0.0))
        # 19/12: box grasps across a corner (cube 3.4 cm, mouse 0.5-1.4 cm wide) squeeze the object out: a box grasp at least this
        # fraction of the object's smallest side, when there is one (0 = off)
        self.rules_min_width_frac = float(par('rules_min_width_frac', 0.0))
        # 19/12: a fist or pinch offered sideways with the object behind the hand (left SIDE cup): every grasp from above meets the
        # opening fingers. When nothing is left, grasps low on the object, level or from below (0/20/40 deg), clear of them
        self.rules_side_low = bool(par('rules_side_low', False))
        # 19/12: a fist or pinch turned up to present the object (supinated 55-75 deg, palm normal z 0.7-0.97) still opens its fingers
        # on release: the release margin for palms up to this normal z (0.6 = as before: SIDE only)
        self.rules_release_nz = float(par('rules_release_nz', 0.6))
        self.rules_low_tilt_w = float(par('rules_low_tilt_w', 0.0))
        self.rules_mid_tilt = bool(par('rules_mid_tilt', False))
        self._published_rule = None
        self.rules_palm_filter = bool(par('rules_palm_filter', False))
        # 23/12 (twin, cards held from the side: in 13 decisions of 24 the first grasp was out of the palm-side cone, refused at every frame, and after
        # rules_lead_s another one took over): with rules_palm_filter, the cone of the decision narrower by this much than the one of the
        # publication, which moves with the palm's normal; when none is inside, the whole cone, then every grasp as without the filter; 0 = as before
        self.rules_palm_inside = np.radians(float(par('rules_palm_inside_deg', 0.0)))
        self.rules_palm_nz = float(par('rules_palm_filter_nz', 2.0))   # ... the filter only with the palm normal's z under this (0.6: palm sideways); 2 = always
        # 23/12 (same trials: closed across its 2 cm the deck was taken 4 times of 4, along its 6 or 9 cm never in 6): True = with the palm sideways,
        # on a thin flat object that the rules take across its thickness, no other grasp may close along another side (grasp_rules.thin_side)
        self.rules_thin_side, self._thin = bool(par('rules_thin_side', False)), None
        # 23/12 night (twin, 28 offers of the cards: the first grasp of the last decision out of the arm's reach in 18 of 28, the tool 50-105 deg
        # off it at the end of the descent, on the fingers; on the other objects 1-5 deg; the palm-side cone had dropped the reachable ones):
        # on a thin flat object held on its side, only grasps the arm can reach, the approach in the palm's plane allowed too, and no other grasp
        # takes over from them. False = as before
        self.rules_thin_reach, self._thin_reached = bool(par('rules_thin_reach', False)), None
        self.rules_upright = bool(par('rules_upright', False))
        self.rules_sphere = bool(par('rules_sphere', False))
        self.rules_cross_view = bool(par('rules_cross_view', False))
        self.rules_multiview = bool(par('rules_multiview', False))
        self.rules_cross_delay = float(par('rules_cross_delay_s', 0.0))
        self.rules_d455_bones = float(par('rules_d455_bones_s', 0.0))   # 22/12: see _d455_only_skeleton; 0 = off
        self.rules_d455_bones_margin = float(par('rules_d455_bones_margin_m', 0.010))
        # 23/12 (twin, the user's 11 offers: in 7 of them the D405 never gives the hand's skeleton, the hand being behind the object, so the
        # rules never decide in time and the robot goes down on a grasp of the policy: 66 % complete of 98 first descents, 31 % when judged
        # under 0.2, against 93 % of 56 on a rule): rules_cross_any = then the D455's bones, whatever way the palm faces, if the D405's hand
        # mask lies on them (rules_cross_view does it for a palm facing sideways only)
        self.rules_cross_any = bool(par('rules_cross_any', False))
        self.rules_retry = float(par('rules_retry_s', 0.0))
        self.rules_reach_w = float(par('rules_reach_w', 0.0))
        self.rules_live_guard = bool(par('rules_live_guard', False)) or self.rules_path_margin > 0.
        self.rules_turn_w = float(par('rules_turn_w', 0.0))
        self.rules_face_w = float(par('rules_face_w', 0.0))
        # 23/12 (twin, cards from the side: closed 34 deg off the face, the deck turned out of the fingers; the can on the palm, 6-20 deg off: 28 %
        # complete against 69 %): True = square closings are looked for and preferred in the side offers too, not only on a palm up
        self.rules_face_any = bool(par('rules_face_any', False))
        self.rules_pad_offset_w = float(par('rules_pad_offset_w', 0.0))
        self.rules_middle_w = float(par('rules_middle_w', 0.0))
        self.rules_adaptive = bool(par('rules_adaptive', False))
        self.rules_release_margin = float(par('rules_release_margin_m', 0.0))
        self.rules_palm_release_margin = float(par('rules_palm_release_margin_m', 0.0))
        self.rules_k = int(par('rules_k', 10))
        # 20/12 (the user: "take the unknown objects as the known ones of a similar shape"); all off by default:
        #  - rules_flat_trust_m > 0: a flat object on the palm (palm up, <= 2.5 cm over it: wallet, coaster, card) is taken as the box
        #    lying on the palm, from above with the pads on its sides; the palm is in view there, so the rules' own clearance from the
        #    hand is trusted: when the evaluator vetoes every rule grasp, those with that clearance or more are kept (in the twin
        #    every flat object of this kind was decided and never published);
        #  - rules_min_close_m > 0: no closing on less than this (a 2 mm ruler read under the 1.5 mm 'closed on nothing'): a thin
        #    strip is closed across its width, as the phone held in a pinch;
        #  - rules_side_max_tilt_deg > 0: on a side offer of an object at least 2 cm thick (a can or a bottle in the fist), no
        #    approach steeper than this (the 90 deg level approaches failed; the hammer and the screwdriver are taken from 0-30 deg)
        self.rules_flat_trust = float(par('rules_flat_trust_m', 0.0))
        # 20/12 (the user: "the flat ones on the palm: from above, or, if they stick out of the hand, from the side there"):
        # rules_flat_over_m > 0: on a flat object on the palm, the part farther than this from every hand point (in the palm's
        # plane) is the overhang; grasps level with the palm come to it from outside and close on its thickness (the lower finger
        # where there is no hand). Up to 4 of them join the decided set
        self.rules_flat_over = float(par('rules_flat_over_m', 0.0))
        # 20/12 (the user's labels on the development set: card and case "from above on the short sides", the disc "from above on the
        # middle diameters"): rules_flat_top true = on a flat object on the palm, grasps straight down the palm's axis (no tilt), through
        # the middle, closing across the short side (and the long one when it fits), the fingertips over the palm; first in the set and
        # kept over the evaluator (they are what the rules decide for this shape, the evaluator never saw it). Needs rules_flat_trust_m > 0
        self.rules_flat_top = bool(par('rules_flat_top', False))
        self.rules_min_close = float(par('rules_min_close_m', 0.0))
        self.rules_side_max_tilt = float(par('rules_side_max_tilt_deg', 0.0))
        self._rules_flat = None
        # 20/12: rules_far_end_m > 0: on a long object offered on its side (pinch, fist: the palm not up), the grasp at least this far
        # from the palm along the object's long axis, towards its free end. The thumb that holds it is often hidden by the object and
        # the skeleton guesses it (the twin with rigid thin parts: pen 78 N, key 901 N on the thumb while the rules saw the hand
        # 20-43 mm away); the free end does not depend on that guess. If no grasp is that far, the farthest third is kept
        self.rules_far_end = float(par('rules_far_end_m', 0.0))
        self.rules_unique = bool(par('rules_unique', False))
        self.rules_min = float(par('rules_min_score', 0.3))
        self._rules_set = None
        self.rules_settle, self.rules_redo = float(par('rules_settle_s', 0.6)), float(par('rules_redo_m', 0.06))
        self.rules_bone_margin, self.rules_skin = float(par('rules_bone_margin_m', 0.006)), float(par('rules_skin_m', 0.012))
        self.rules_now_frac = float(par('rules_now_frac', 0.0))   # 23/12: the view of the moment when it has this part of the best one's points
        self.rules_in_range = bool(par('rules_in_range', False))   # 23/12: see the decision; False = as before
        # 23/12 (twin, 328 descents: 101 on a grasp the rules never chose, 64 % complete against 84 %): the CEM's samples and the recentred
        # copies follow the rules' grasps, and top_bonus (0.03) alone took any of them from above over rules_min_score (0.02). > 0: a
        # grasp that is not one of the rules' needs this much from the evaluator itself; 0 = as before
        self.rules_others_min = float(par('rules_others_min_score', 0.0))
        # 23/12 (twin: after the decision another grasp went out at nearly every frame, 'rule 0, fill, recentre, rule 0', during the descent
        # too, each time a live check refused the first for one frame): rules_lead_s > 0: one grasp at a time. The one published stays the
        # only candidate until the checks have refused it for this long; one that is not the rules' is kept in the same way; 0 = as before
        # 23/12 (twin, 328 descents: a rules' grasp with the evaluator over 0.3 94 % complete, under it 74 %): rules_good_score > 0: at the
        # choice, the rules' grasps with at least this much from the evaluator come before the others, each group in the rules' own order
        self.rules_good = float(par('rules_good_score', 0.0))
        # 23/12 (186 descents: published at >= 0.3 just before it 94 % complete, under it 68 %; of 62 under it, 59 had a grasp >= 0.3 at the
        # decision, 15 of them not the rules'; and the published score was capped by the grasps before it in the list):
        # rules_true_score: the message carries the evaluator's own score; rules_good_any: a good grasp of any origin comes before a bad
        # one of the rules; rules_bad_s > 0: the published grasp under rules_good_score for so long gives way to a good one of the list,
        # and with rules_redo_bad, when there is none, the rules decide again on the last views (at most every 0.8 s)
        self.rules_true_score, self.rules_good_any = bool(par('rules_true_score', False)), bool(par('rules_good_any', False))
        self.rules_bad_s, self.rules_redo_bad = float(par('rules_bad_s', 0.0)), bool(par('rules_redo_bad', False))
        self._bad_since, self._redo_for = None, None
        # 23/12 (twin, known offers with two or more of the rules' grasps approved at the decision: 88 % complete, 171 of 195, when one of them leads at the
        # descent, 60 %, 59 of 98, when the evaluator dropped them under rules_good_score for a moment and another grasp took over): rules_hold_n
        # > 0: with at least this many approved at the decision, the other grasps come after all of the rules' own; 0 = as before
        self.rules_hold_n, self._approved = int(par('rules_hold_n', 0)), None
        self.rules_lead_s, self._lead, self._rules_sh = float(par('rules_lead_s', 0.0)), None, np.zeros(3)
        # 23/12 (the cup in the left hand, 15 of 31: the tracked palm 6-7 cm off a hand that moved 3, every jump a new decision, a cup
        # 'full' in 4 of 10): rules_hollow_s > 0: an object once seen hollow stays hollow for the offer, on its rim only, unless no rim
        # grasp fits for that long; rules_object_still_m > 0 (with rules_track_freeze): the palm's motion counts only if the object the
        # D405 sees has left its place by more than this
        self.rules_hollow_s, self._hollow, self._hollow_since = float(par('rules_hollow_s', 0.0)), None, None
        self.rules_object_still, self._object_still_t = float(par('rules_object_still_m', 0.0)), -np.inf
        self.rules_track_freeze = bool(par('rules_track_freeze', False))   # 23/12: the decided grasps stay where they are until the next decision
        # 23/12: > 0: the decided grasps, frozen, are brought to the middle of what the next rules_recentre_n views see between the fingers
        # (grasp_rules.recentre), at most this far, while the D405 is still rules_recentre_from_m or more from the grasp. 0 = as before
        # 23/12 (the user: "try the can from the side too, on its body"): rules_body = a standing round solid on the open palm is taken across its
        # body first, the closing through its own axis as its surface gives it (grasp_rules.body_grasps), the other grasps after
        self.rules_body = bool(par('rules_body', False))
        # the evaluator gives them 0.00 in most decisions: it never saw a level grasp over an open palm (palm_approach_deg kept them out of its
        # scenes): rules_body_score > 0 = at least this score for them where it has one; every check of the hand's distance stays
        self.rules_body_score, self._body_R = float(par('rules_body_score', 0.0)), np.zeros((0, 3, 3))
        # 23/12: how far from the hand (its margin on the bones apart) a grasp through the axis must be to come first: with the 8 mm of the
        # others 4 of the first 12 decisions on the can had one at 6-7 mm and took an old one, over 30 N on the can in 3 of 4
        self.rules_body_clear = float(par('rules_body_clear_m', 0.008))
        self.rules_body_varied = bool(par('rules_body_varied', False))   # 23/12: grasp_rules.varied, 4 across and 2 from above instead of 3 near copies of each
        self.known_gap = float(par('rules_body_gap_m', 0.045))   # 23/12: grasp_pose_base._known_place: a 12 cm can's middle is 6 cm under its lid
        self.rules_recentre = float(par('rules_recentre_m', 0.0))
        self.rules_recentre_min, self.rules_recentre_n = float(par('rules_recentre_min_m', 0.003)), int(par('rules_recentre_n', 5))
        self.rules_recentre_from = float(par('rules_recentre_from_m', 0.13))
        self.rules_track_still = bool(par('rules_track_still', False))   # 23/12: grasp_rules.still_shift; False = as before
        self.rules_lock_view = bool(par('rules_lock_view', False))   # 23/12: grasp_rules.lock_to_view; False = as before
        self.rules_dump = str(par('rules_dump_dir', ''))
        if self.rules_dump == 'antic':   # 23/12: beside the twin's own dump, one directory per run
            self.rules_dump = os.path.join(self.antic_dir, 'regole') if self.antic_dir else ''
        # 23/12: angle_net.py: the rules' first grasp gives way to one whose closing is more probably within the pads' friction cone
        self.rules_angle, self.rules_angle_enough = None, float(par('rules_angle_enough', 0.8))
        self.rules_angle_gain, path_ = float(par('rules_angle_gain', 0.2)), str(par('rules_angle_net', ''))
        if path_:
            from franka_experiments.utils.angle_net import AngleJudge
            self.rules_angle = AngleJudge(path_, 'cuda' if torch.cuda.is_available() else 'cpu')
            self.get_logger().info(f'rules_mode: closing angle judged by {path_}')
        self.rules_shift_net, path_ = None, str(par('rules_shift_net', ''))   # 23/12: grasp_shift.py: the grasps moved to the object's middle
        shift_max = float(par('rules_shift_max_m', 0.01))                    # ... at most this far
        if path_:
            from franka_experiments.utils.grasp_shift import Shifter
            self.rules_shift_net = Shifter(path_, shift_max, 'cuda' if torch.cuda.is_available() else 'cpu')
            self.get_logger().info(f'rules_mode: grasps moved to the middle by {path_}, at most {100 * shift_max:.1f} cm')
        self.rules_depth, self.rules_depth_clear = float(par('rules_depth_m', 0.0)), float(par('rules_depth_clear_m', 0.006))   # 22/12: grasp_rules.deepest; 0 = off
        self.rules_edge = float(par('rules_edge_m', 0.0))   # 22/12: grasp_rules.edges_last; 0 = off
        self.rules_cam_free_extra = float(par('rules_cam_free_extra_m', 0.0))   # 22/12: free to turn 180 deg only with this much more clearance
        self.rules_core, self.rules_gate = int(par('rules_core_px', 4)), float(par('rules_gate_m', 0.012))
        self.rules_palm_cut = float(par('rules_palm_cut_m', 0.010))
        self.rules_still = float(par('rules_still_m', 0.03))
        self.rules_gap, self.rules_skel_palm = float(par('rules_gap_s', 0.6)), float(par('rules_skel_palm_m', 0.05))
        self.rules_min_skin = int(par('rules_min_skin', 10))   # the bogus skeletons had 0; real ones 15-700
        self._rules_t0 = None
        if self.rules_mode:
            from franka_experiments.utils import grasp_rules as GRm
            self.GR = GRm
            GRm.CAMERA = tuple(0.5 * (self.camera_bounds[0] + self.camera_bounds[1]))
            GRm.CAMERA_HALF = tuple(0.5 * (self.camera_bounds[1] - self.camera_bounds[0]))
            wt_ = float(par('rules_wide_thin', 0.0))   # 12/12: grasp_rules.WIDE_NEEDS_THIN (round objects on their equator, not their cap)
            if wt_ > 0.0:
                GRm.WIDE_NEEDS_THIN = wt_
            # 12/12 night (twin RU + RY: the right hand's failed closes 12 deg from the giver's fingers, the held ones 30-57 deg):
            # rules_fingers_w > 0 = grasp_rules' 'along' weight, closing near the finger axis (D405 skeleton wrist -> middle knuckle) costs more
            self.rules_fingers_w = float(par('rules_fingers_w', 0.0))
            # rules_fingers_min_deg > 0: the candidates closing within this angle of the giver's fingers are dropped when others remain
            # (the evaluator chooses among the rules' picks: a cost alone did not change the choice, twin F5)
            self.rules_fingers_min = float(par('rules_fingers_min_deg', 0.0))
            # 13/12 night (RU + RY replayed: the right hand's mouse / cube / can taken from the side or obliquely, 30-75 deg, where the
            # left hand's were from above): rules_tilt_w > 0 = grasp_rules' tilt weight (0.7), rules_hand_prefer_m > 0 = its HAND_PREFER
            # (8 mm: grasps nearer the hand go after all the others, whatever their tilt); 0 = as they are
            # 13/12: rules_margin_w > 0 = the fingers' gap to the object on the way in (grasp_rules.finger_margin) in the rules' cost
            # 14/12: rules_side_deep = side grasps close at the middle of the object (grasp_rules.SIDE_DEEP)
            if bool(par('rules_side_deep', False)):
                GRm.SIDE_DEEP = True
            if bool(par('rules_full_slice', False)):      # 14/12: grasp_rules.FULL_SLICE
                GRm.FULL_SLICE = True
            if bool(par('rules_stand_from_palm', False)):  # 14/12: grasp_rules.STAND_FROM_PALM
                GRm.STAND_FROM_PALM = True
            mw_ = float(par('rules_margin_w', 0.0))
            if mw_ > 0.0:
                GRm.MARGIN_ON = True
                GRm.W = dict(GRm.W, margin=mw_)
            tw_, hp_ = float(par('rules_tilt_w', 0.0)), float(par('rules_hand_prefer_m', 0.0))
            GRm.SWEEP_BOTH = bool(par('rules_sweep_both', False))   # 22/12: see grasp_rules.release_sweep
            GRm.HAND_BODY = GRm.HAND_BODY_MESH if bool(par('rules_body_mesh', False)) else GRm.HAND_BODY_OLD   # 22/12: see grasp_rules.HAND_BODY
            if tw_ > 0.0:
                GRm.W = dict(GRm.W, tilt=tw_)
            if hp_ > 0.0:
                GRm.HAND_PREFER = hp_
        # 12/12 (the user: "the twin's hand mask, as the real KUKA"): rules_hands_mask: object_in_hand's D405 hands mask (the
        # hand-object net, /handover/d405_hands_mask, half size) takes the hand's pixels off the object (dilated rules_hands_dil_px)
        # and gives the hand's seen skin to the rules, beside the skeleton
        self.rules_hands_mask = bool(par('rules_hands_mask', False))
        if self.rules_path_margin > 0. and not (self.rules_mode and self.rules_hands_mask):
            raise ValueError('rules_path_margin_m requires rules_mode and rules_hands_mask')
        self.rules_hands_dil = int(par('rules_hands_dil_px', 3))
        # 12/12 (the user: "the different colour of hand and object can help the segmentation"): rules_color: on the mask's border
        # band (outside the core) a pixel coloured like the hand's core (Lab, Mahalanobis) more than like the object's core is hand.
        # Only when the two cores' colours are apart (rules_color_sep: the Bhattacharyya distance of the two Gaussians): a skin-
        # coloured object (wood, cardboard) keeps its mask as it is (cf. GrabCut, Rother et al., SIGGRAPH 2004: per-image colour
        # models of the two regions)
        # 12/12 (the user: "the real D405 mask and, combined, the D455 for the height"): rules_d455: at the decision, the D455 depth
        # points over the D405 object's footprint (within rules_d455_margin_m across the palm normal), between the palm skin and the
        # object's top, off the hand's bones -> added to the object: the sides the D405 does not see from above (a standing can seen
        # by its lid only). Shape only: the D455 (~1 m away, a few mm of depth noise and of calibration between the cameras) adds
        # points, the D405 points stay where they are
        self.rules_d455 = bool(par('rules_d455', False))
        self.rules_d455_margin = float(par('rules_d455_margin_m', 0.012))
        self._d455 = []
        if self.rules_mode and self.rules_d455:
            from sensor_msgs.msg import Image as _Img2, CameraInfo as _CI
            from rclpy.qos import qos_profile_sensor_data as _qs2
            self.create_subscription(_CI, '/camera/camera/aligned_depth_to_color/camera_info', lambda m: setattr(self, '_d455_info', m), _qs2)
            self.create_subscription(_Img2, '/camera/camera/aligned_depth_to_color/image_raw', self._on_d455_depth, _qs2)
        self.rules_track = bool(par('rules_track', False))
        self.rules_track_prior = bool(par('rules_track_prior', False))
        self.rules_track_max = float(par('rules_track_max_m', 0.03))
        self.rules_color = bool(par('rules_color', False))
        self.rules_color_sep = float(par('rules_color_sep', 1.0))
        self._hands_masks, self._rules_hand_px = [], 0
        if self.rules_mode and self.rules_hands_mask:
            from sensor_msgs.msg import Image as _Img
            from rclpy.qos import qos_profile_sensor_data as _qs
            self.create_subscription(_Img, '/handover/d405_hands_mask', self._on_hands_mask, _qs)
        # stable_choice (11/12 evening, the user: "not always from above, it depends; take the one that on average stays the same or
        # similar"): utils.handover_candidates.StableChoice orders the candidates by the family that keeps coming back over the
        # last frames. With tier_rule the tiers are then a soft bonus in the votes (tier_bonus, half of it for the second tier),
        # not caps: the shape read from one D405 frame changes a lot (T41: the ball 11 cm wide, the cube 4 x 5 and 10 x 12)
        self.stable, self.tier_bonus = None, float(par('tier_bonus', 0.10))
        if bool(par('stable_choice', False)):
            from franka_experiments.utils import handover_candidates as HCs
            self.stable = HCs.StableChoice(margin=float(par('stable_margin', 0.2)), tau_s=float(par('stable_tau_s', 0.6)),
                                           mix=float(par('stable_mix', 0.3)))
        self.extra_gap = float(par('extra_hand_gap_m', 0.0))  # 7/11 test: more margin from the hand in the node's checks, default none
        self.rng = np.random.default_rng(0)
        self._kind_n, self._kind_t = {}, 0.0
        self.reach_top_k = int(par('reach_rank_top_k', 0))
        self.reach_weight = float(par('reach_rank_weight', 0.03))
        self._reach_state = None
        if self.reach_top_k > 0 or self.rules_reach_w > 0.0 or self.rules_turn_w > 0.0 or self.rules_live_guard or self.rules_thin_reach:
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

    def _check_rule_poses(self, free, tips, axes, depths, state):
        """Recheck the tracked poses after the collision stage chose the camera heading."""
        hp = self._frame_palm()
        if hp is None:
            free[:] = False
            return
        t, _, normal = hp
        sweep = None
        margin = self.rules_release_margin if normal[2] < .6 else self.rules_palm_release_margin
        if margin > 0.:
            raw = HG.hand_frame_at(self, t)
            if raw is not None and abs(raw[0] - t) <= 0.15:
                sweep = self.GR.release_sweep(raw[1], normal)
            if sweep is None:
                free[:] = False
                return
        lift_margin = getattr(self, 'rules_lift_margin', 0.)
        path_margin = getattr(self, 'rules_path_margin', 0.)
        if path_margin > 0.:
            obj = getattr(self, '_obj_frame', None)
            if obj is None or not len(obj) or getattr(self, '_obj_frame_t', None) != t:
                free[:] = False
                return
        skin_r = 0.
        if lift_margin > 0. or path_margin > 0.:
            skin = getattr(self, '_hand_frame', None)
            bones = getattr(self, '_skeleton_now', None)
            if getattr(self, '_bones_d455', False) and bones is not None:
                # 22/12: no D405 skin to check on: the D455's bones, as thick as when the grasp was decided, plus the skin seen, if any
                a_, b_ = np.asarray(bones[0], float), np.asarray(bones[1], float)
                skin = np.vstack([a_ + s_ * (b_ - a_) for s_ in np.linspace(0.0, 1.0, 6)] + ([skin] if skin is not None and len(skin) else []))
                skin_r = HG.BONE_R + self.rules_d455_bones_margin
            if skin is None or len(skin) < self.rules_min_skin:
                free[:] = False
                return
            if path_margin <= 0.:
                skin = skin[::max(1, len(skin) // 600)]
        for i in np.flatnonzero(free):
            a, y = axes[i, :, 0], axes[i, :, 1]
            R = np.column_stack((np.cross(y, a), y, a))
            p = tips[i] - (1. - self.tcp_at_depth) * depths[i] * a
            if sweep is not None:
                if not self.GR.release_clear(p, R, sweep, HG.BONE_R + margin):
                    free[i] = False
                    continue
                # A wrist flip can clear the static cloud but intersect the
                # moving thumb with the D405. Publish the checked side only.
                if (i not in self._cam_locked
                        and not self.GR.release_clear(p, R * [-1., -1., 1.], sweep, HG.BONE_R + margin + getattr(self, 'rules_cam_free_extra', 0.))):
                    self._cam_locked.add(int(i))
            if lift_margin > 0.:
                if not self.GR.lift_clear(p, R, skin, skin_r, lift_margin):
                    free[i] = False
                    continue
                if i not in self._cam_locked and not self.GR.lift_clear(p, R * [-1., -1., 1.], skin, skin_r, lift_margin + getattr(self, 'rules_cam_free_extra', 0.)):
                    self._cam_locked.add(int(i))
            if path_margin > 0.:
                if not self.GR.path_clear(p, R, skin, skin_r, obj, path_margin):
                    free[i] = False
                    continue
                if i not in self._cam_locked and not self.GR.path_clear(p, R * [-1., -1., 1.], skin, skin_r, obj, path_margin + getattr(self, 'rules_cam_free_extra', 0.)):
                    self._cam_locked.add(int(i))
            if i in self._cam_locked:
                # The symmetric solution returned by factors() is unavailable
                # here. Check the actual heading without forcing a wrist flip.
                free[i] = (state is not None and abs(t - state[0]) <= 0.25
                           and self._reach.solve(state[1], p, R) is not None)

    def _collision_free(self, points, g, ok, tips, axes):
        free = super()._collision_free(points, g, ok, tips, axes)
        state = getattr(self, '_reach_state', None)
        if (getattr(self, 'rules_live_guard', False) and free.any()
                and (self._rules_n or self.rules_side_policy_delay >= 0. or getattr(self, 'rules_path_margin', 0.) > 0.
                     or getattr(self, 'rules_mix', False)
                     or (getattr(self, 'antic_net', None) is not None
                         and (getattr(self, 'antic_after_s', 0.) <= 0. or getattr(self, '_antic_frame', False))))):
            # Apply the same dynamic thumb, camera and reach checks to the
            # policy proposals used while no geometric pose is available.
            self._check_rule_poses(free, tips, axes, g['depth'], state)
        if getattr(self, 'reach_top_k', 0) <= 0 or state is None or getattr(self, '_rules_n', 0):
            return free   # 12/12: rules_mode: the rules check the reach and their pick stays (no re-ranking)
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
            self.get_logger().info(f'rl_grasps {np.median(self._t_rl):.1f} ms median, {np.max(self._t_rl):.1f} max ({parts})'
                                   + (f', too-close frames so far {getattr(self, "close_frames", 0)}' if self.max_close_frac > 0.0 or self.min_obj_depth > 0.0 else ''))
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
                            hand=gt['grasp_sim_hand'], held=self._held, offset=RL.OFFSET_M,
                            kinds=np.asarray(getattr(self, '_pending_kinds', []), dtype=str))

    def _side_candidates(self, obs, cv, A, palm_z):
        """side_v2 (11/12): flat grasps from the robot's side on a tall object held on an upturned palm, as policy actions."""
        P = RL._obj_points(obs, cv, A)
        if len(P) < 20:
            return np.zeros((0, RL.ACT_DIM))
        top = float(np.percentile(P[:, 2], 98))
        self._side_tall = top - palm_z >= self.side_min_h
        if not self._side_tall:
            return np.zeros((0, RL.ACT_DIM))
        poses_p, poses_R = [], []
        for az in np.radians(self.side_az):
            for tilt in np.radians((0.0, 10.0)):
                ap = A @ np.array([np.cos(tilt) * np.cos(az), np.cos(tilt) * np.sin(az), -np.sin(tilt)])
                y = np.cross(RL.Z, ap)
                y /= np.linalg.norm(y)
                for dz in (0.025, 0.04):
                    z = max(top - dz, palm_z + 0.03)
                    band = P[np.abs(P[:, 2] - z) < 0.01]
                    if len(band) < 5:
                        continue
                    w = band @ y
                    if np.ptp(w) > RL.FINGER_OPEN * 2.0 - 0.004:   # wider than the open gripper (8 cm) with a 2 mm margin a side
                        continue
                    c = cv + (0.5 * (w.min() + w.max()) - cv @ y) * y
                    p = c + RL.PAD_CENTRE * ap
                    p[2] = z
                    poses_p.append(p)
                    poses_R.append(np.column_stack([np.cross(y, ap), y, ap]))
        return RL.action_of_batch(poses_p, poses_R, cv, A) if poses_p else np.zeros((0, RL.ACT_DIM))

    def _on_hands_mask(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        m = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width) > 0
        self._hands_masks = [x for x in self._hands_masks if t - x[0] < 1.0] + [(t, m)]

    def _on_d455_depth(self, msg):
        if not self.rules_d455 or getattr(self, '_d455_info', None) is None:
            return
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self._d455 = [x for x in self._d455 if t - x[0] < 0.3] + [(t, msg)]

    def _d455_transform(self, msg):
        T = getattr(self, '_main_T', None)
        if T is None:
            # the main camera's pose from camera_extrinsics.yaml (the perception's own calibration, not in the TF tree), base frame
            import yaml
            from ament_index_python.packages import get_package_share_directory
            from scipy.spatial.transform import Rotation as _Rot
            e = yaml.safe_load(open(os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'camera_extrinsics.yaml')))
            T = np.eye(4)
            T[:3, :3] = _Rot.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix()
            T[:3, 3] = [e['translation'][k] for k in 'xyz']
            self._main_T = T
            self.get_logger().info(f'rules_mode: D455 pose from camera_extrinsics.yaml ({e["parent_frame"]} -> {e["child_frame"]}), frame of the images {msg.header.frame_id}')
        return T

    def _d455_points(self, obj, palm, n, bones, t):
        """rules_d455 (see __init__): D455 points of the object's unseen sides, base frame (or an empty array)."""
        if not self._d455:
            return np.zeros((0, 3))
        tm, msg = min(self._d455, key=lambda x: abs(x[0] - t))
        if abs(tm - t) > 0.05:
            return np.zeros((0, 3))
        info = self._d455_info
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        T = self._d455_transform(msg)
        Pc = (obj - T[:3, 3]) @ T[:3, :3]
        Pc = Pc[Pc[:, 2] > 0.1]
        if len(Pc) < 10:
            return np.zeros((0, 3))
        u, v = fx * Pc[:, 0] / Pc[:, 2] + cx, fy * Pc[:, 1] / Pc[:, 2] + cy
        z0 = float(np.median(Pc[:, 2]))
        pad = int(np.ceil(0.04 * fx / z0))
        u0, u1 = max(0, int(u.min()) - pad), min(msg.width - 1, int(u.max()) + pad)
        v0, v1 = max(0, int(v.min()) - pad), min(msg.height - 1, int(v.max()) + 2 * pad)   # more below: the sides under the top
        if u1 <= u0 or v1 <= v0:
            return np.zeros((0, 3))
        D = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)[v0:v1 + 1, u0:u1 + 1].astype(np.float32) * 0.001
        vv, uu = np.nonzero(D > 0.1)
        if not len(vv):
            return np.zeros((0, 3))
        z = D[vv, uu]
        Q = np.column_stack([(uu + u0 - cx) * z / fx, (vv + v0 - cy) * z / fy, z]) @ T[:3, :3].T + T[:3, 3]
        base = palm + HP.SKIN_M * n
        h, ho = (Q - base) @ n, (obj - base) @ n
        keep = (h > 0.005) & (h < float(ho.max()) + 0.005)
        Q, h = Q[keep], h[keep]
        if not len(Q):
            return Q
        flat = lambda X: X - np.outer((X - base) @ n, n)   # across the palm normal
        from scipy.spatial import cKDTree
        d, _ = cKDTree(flat(obj)[::max(1, len(obj) // 1500)]).query(flat(Q), distance_upper_bound=self.rules_d455_margin)
        Q = Q[np.isfinite(d)]
        if len(Q) and bones is not None:
            Q = Q[HG.seg_dist(Q, *bones).min(1) >= HG.BONE_R + 0.012]
        return Q[::max(1, len(Q) // 600)]

    def _color_refine(self, rgb, region, core, hm, vv, uu, in_obj):
        """rules_color (see __init__): border pixels of the object coloured like the hand -> not object."""
        if core is None:
            core = cv2.erode(region.astype(np.uint8), np.ones((2 * self.rules_core + 1,) * 2, np.uint8)) > 0
        hcore = cv2.erode(hm.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
        lab = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2LAB).astype(np.float32)
        def gauss(m):
            x = lab[m][::max(1, int(m.sum()) // 3000)]
            if len(x) < 50:
                return None
            return x.mean(0), np.cov(x.T) + np.eye(3) * 4.0
        go, gh = gauss(core), gauss(hcore & ~region)
        if go is None or gh is None:
            return in_obj
        (mo, So), (mh, Sh) = go, gh
        Sm = 0.5 * (So + Sh)
        dm = mo - mh
        bd = float(0.125 * dm @ np.linalg.solve(Sm, dm) + 0.5 * np.log(np.linalg.det(Sm) / np.sqrt(np.linalg.det(So) * np.linalg.det(Sh))))
        self.color_sep = bd
        if bd < self.rules_color_sep:
            self.color_skip = getattr(self, 'color_skip', 0) + 1
            return in_obj
        idx = np.flatnonzero(in_obj)   # the whole mask (the bleed can be thicker than the core's erosion); the core gave the colours
        if not len(idx):
            return in_obj
        x = lab[vv[idx], uu[idx]]
        def nll(x, m, S):
            d = x - m
            return 0.5 * np.einsum('ij,ij->i', d @ np.linalg.inv(S), d) + 0.5 * np.log(np.linalg.det(S))
        hand_like = nll(x, mh, Sh) < nll(x, mo, So)
        in_obj = in_obj.copy()
        in_obj[idx[hand_like]] = False
        self.color_cut = getattr(self, 'color_cut', 0) + int(hand_like.sum())
        return in_obj

    def _hands_mask_at(self, shape):
        """The hands mask of the frame being processed (full size, bool), None if there is none within 50 ms."""
        st = getattr(self, '_stamp', None)
        if st is None or not self._hands_masks:
            return None
        t = st.sec + 1e-9 * st.nanosec
        tm, m = min(self._hands_masks, key=lambda x: abs(x[0] - t))
        if abs(tm - t) > 0.05:
            self.hands_mask_miss = getattr(self, 'hands_mask_miss', 0) + 1
            return None
        self._hand_mask_t = tm
        if m.shape != tuple(shape):
            m = cv2.resize(m.astype(np.uint8), (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST) > 0
        return m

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

    def _match_hand_depth(self, t, obj):
        """Use only the current D405 mask and a recent D455 skeleton."""
        self._multiview_hand = None
        raw = self._raw21
        skin = self._hand_frame
        mask_t = getattr(self, '_hand_mask_t', None)
        if (t is None or raw is None or mask_t is None or skin is None or len(skin) < self.rules_min_skin
                or not self.palms or not self.normals or not self._d455):
            return
        tp, palm = min(list(self.palms), key=lambda x: abs(x[0] - t))
        tn, normal = min(list(self.normals), key=lambda x: abs(x[0] - t))
        td, msg = min(self._d455, key=lambda x: abs(x[0] - t))
        times = (t, raw[0], mask_t, tp, tn, td)
        if not np.isfinite(times).all() or max(times) - min(times) > .05:
            return
        if not np.isfinite(normal).all() or abs(normal[2]) >= .5 or np.linalg.norm(normal) < .9:
            return
        if np.linalg.norm(np.median(raw[1][[5, 9, 13, 17]], axis=0) - palm) > self.rules_skel_palm:
            return
        try:
            camera = self._d455_transform(msg)
        except Exception as exc:
            self.get_logger().warn(f'multiview: missing D455 calibration: {exc}', throttle_duration_sec=5.0)
            return
        kp = self.GR.multiview_hand(raw[1], palm, camera[:3, 3], self._pose[1], obj, skin)
        if kp is raw[1]:
            return
        # The D455 must independently confirm the foreground depth. A
        # tracker-filled hole or a nearer occluder cannot support a repair.
        changed = np.any(kp != raw[1], axis=1)
        measured = (raw[1][changed] - camera[:3, 3]) @ camera[:3, :3]
        if (np.any(measured[:, 2] <= .1) or msg.encoding != '16UC1'
                or len(msg.data) != 2 * msg.height * msg.width):
            return
        depth = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
        k = self._d455_info.k
        for x, y, z in measured:
            u, v = round(k[0] * x / z + k[2]), round(k[4] * y / z + k[5])
            if not (2 <= u < msg.width - 2 and 2 <= v < msg.height - 2):
                return
            patch = depth[v - 2:v + 3, u - 2:u + 3] * .001
            if np.count_nonzero(np.abs(patch - z) < .010) < 13 or np.any((patch > 0) & (patch < z - .015)):
                return
        self._multiview_hand = (raw, min(times), max(times), kp)
        self.get_logger().info(f'multiview: corrected {changed.sum()} depths', throttle_duration_sec=1.0)

    def _cross_view_skeleton(self, t, skin, palm):
        """Use D455 bones for an occluded grasp only with matching D405 hand pixels."""
        raw = HG.hand_frame_at(self, t)
        if raw is None or not abs(t - raw[0]) <= 0.1 or skin is None or len(skin) < self.rules_min_skin:
            return None
        skeleton = HG.skeleton_of(raw[1])
        if skeleton is None or np.min(np.linalg.norm(np.vstack(skeleton) - palm, axis=1)) > self.rules_skel_palm:
            return None
        distance = HG.seg_dist(skin, *skeleton).min(1)
        if np.count_nonzero(distance < HG.BONE_R + self.rules_skin) < self.rules_min_skin:
            return None
        return skeleton

    def _d455_only_skeleton(self, t, palm):
        """22/12 (twin W1: 7 of 12 offers never descended had no or a late decision, mostly fists, 'no D405 skeleton': the hand hidden
        behind the object in the D405, so its bones could not be matched to the D405 mask either). rules_d455_bones_s > 0: after that
        long without D405 bones the D455's are used alone, with rules_d455_bones_margin_m more around every bone (no skin to check them on)."""
        wait = getattr(self, 'rules_d455_bones', 0.0)
        if wait <= 0.0:
            return None
        since = getattr(self, '_no_bones_since', None)
        if since is None or not 0.0 <= t - getattr(self, '_no_bones_t', -np.inf) <= self.rules_gap:
            self._no_bones_since = since = t
        self._no_bones_t = t
        if t - since < wait:
            return None
        raw = HG.hand_frame_at(self, t)
        if raw is None or not abs(t - raw[0]) <= 0.1:
            return None
        skeleton = HG.skeleton_of(raw[1])
        if skeleton is None or np.min(np.linalg.norm(np.vstack(skeleton) - palm, axis=1)) > self.rules_skel_palm:
            return None
        self.get_logger().info('rules_mode: bones from the D455 alone, wider margin', throttle_duration_sec=1.0)
        return skeleton

    def _side_policy_ready(self):
        """Allow RU proposals on a side offer still awaiting its first rule."""
        if self.rules_side_policy_delay < 0. or not self.rules_live_guard or self.rules_release_margin <= 0.:
            return False
        frame = self._frame_palm()
        if frame is None or self._rules_set is not None or self._skeleton_now is None:
            return False
        t, palm, normal = frame
        since = getattr(self, '_rules_side_since', None)
        if since is None or t - since < self.rules_side_policy_delay or abs(normal[2]) >= .5:
            return False
        skin = self._hand_frame
        if skin is None or len(skin) < self.rules_min_skin:
            return False
        bones = self._skeleton_now
        if np.min(np.linalg.norm(np.vstack(bones) - palm, axis=1)) > self.rules_skel_palm:
            return False
        distance = HG.seg_dist(skin, *bones).min(1)
        return np.count_nonzero(distance < HG.BONE_R + self.rules_skin) >= self.rules_min_skin

    def _judge_published(self, own, t):
        """rules_bad_s: since when the evaluator has been against the grasp that goes out (of this decision)."""
        d = self._rules_set[0]
        if own >= self.rules_good:
            self._bad_since = None
        elif self._bad_since is None or self._bad_since[0] != d or t - self._bad_since[2] > 0.5:
            self._bad_since = (d, t, t)
        else:
            self._bad_since = (d, self._bad_since[1], t)

    def _gives_way(self, ids, judged, t):
        """The published grasp has been bad for rules_bad_s: True when the list has a good one; without one, a new decision is asked for."""
        b, rs = self._bad_since, self._rules_set
        if self.rules_bad_s <= 0. or b is None or b[0] != rs[0] or t - b[1] < self.rules_bad_s:
            return False
        if any(judged[i] >= self.rules_good for i in ids):
            return True
        if self.rules_redo_bad and t - rs[0] >= 0.8:
            self._redo_for = rs[0]
        return False

    def _rules_held(self, judged=None):
        """rules_hold_n: True when enough grasps of this decision were approved the first time the evaluator saw them (`judged`, that time)."""
        if self.rules_hold_n <= 0 or self._rules_set is None:
            return False
        if judged is not None and (self._approved is None or self._approved[0] != self._rules_set[0]):
            self._approved = (self._rules_set[0], int((np.asarray(judged, dtype=float) >= self.rules_good).sum()))
        return self._approved is not None and self._approved[0] == self._rules_set[0] and self._approved[1] >= self.rules_hold_n

    def _reachable(self, C, q, most=60):
        """rules_thin_reach: of the first `most` different grasps, those the arm reaches from the joints `q`: the grasp and 8 cm back along it."""
        ref, flip, out = self._reach.tcp_rotation(q), np.diag([-1., -1., 1.]), []
        for c in self.GR.shortlist(C, most, True):
            R = c['R'] if np.trace(c['R'].T @ ref) >= np.trace((c['R'] @ flip).T @ ref) else c['R'] @ flip
            for R_ in (R, R @ flip):
                goal = self._reach.solve(q, c['p'], R_)
                if goal is not None and self._reach.solve(goal, c['p'] - 0.08 * R_[:, 2], R_) is not None:
                    out.append(c)
                    break
        return out

    def _palm_lets(self, C, n):
        """rules_palm_filter: the grasps that the palm-side check at publication would let by (those across a standing round body go level)."""
        A = np.array([c['R'][:, 2] for c in C])
        level = np.array([c['kind'] == 'body' for c in C]) & (np.abs(A @ n) < np.sin(np.radians(25.)))
        if self.rules_palm_inside <= 0.:
            return [c for c, ok in zip(C, HG.palm_side_ok(A, n, self.palm_approach, self.palm_top_deg) | level) if ok]
        for cone in (self.palm_approach - self.rules_palm_inside, self.palm_approach):
            ok = HG.palm_side_ok(A, n, cone, self.palm_top_deg) | level
            if ok.any():
                return [c for c, k in zip(C, ok) if k]
        return C

    def _body_lets(self, C, t, obj, H, r, more=0.003):
        """The grasps across a round body that the live checks at publication would let by: as far from the D455's bones as d455_skeleton_gap_m (and
        `more`), the Franka Hand's body, the D405 and its mount off the object and the hand. 11 of the first 26 decided on the can were refused
        there at every frame and one from above on its rim was taken instead."""
        if not C:
            return np.zeros(0, bool)
        R, p, w = np.array([c['R'] for c in C]), np.array([c['p'] for c in C]), np.array([c['width'] for c in C])
        axes = np.stack([R[:, :, 2], R[:, :, 1], np.cross(R[:, :, 2], R[:, :, 1])], 2)
        ok = np.ones(len(C), bool)
        raw = HG.hand_frame_at(self, t) if self.d455_gap > 0. else None
        sk = HG.skeleton_of(raw[1]) if raw is not None and abs(raw[0] - t) <= 0.15 else None
        if sk is not None:
            ok = HG.skeleton_clear(p, axes, w, *sk, gap=self.d455_gap + more)
        if getattr(self, 'cam_check', False) and ok.any():
            points, t_ = HG.voxels(np.vstack([obj, H[r == 0.]])), p - DEPTH0 * axes[:, :, 0]
            d = np.full(len(C), DEPTH0)
            sides = [HG.camera_hits(points, t_, axes, d, side, self.camera_bounds) for side in (1., -1.)]
            ok &= ~HG.hand_body_hits(points, t_, axes, d) & ~(sides[0] & sides[1])
        return ok

    def _body_rules(self):
        """Which grasps of the decision go across a standing round body (by their rotation: the list may have been reordered since)."""
        if not len(self._body_R) or self._rules_set is None:
            return np.zeros(0, int)
        R = self._rules_set[3][:self._rules_n]
        return np.flatnonzero(np.abs(R[:, None] - self._body_R[None]).max((2, 3)).min(1) < 1e-6)

    def _trust_body(self, scores):
        """rules_body_score: the scores with at least that much for the grasps across a standing body; a refused one (negative, nan) stays so."""
        s, b = np.array(scores, dtype=np.float64), RLPoseNode._body_rules(self)
        s[b] = np.where(s[b] >= 0., np.maximum(s[b], self.rules_body_score), s[b])
        return s

    def _lead_goes_on(self, kind, i, t):
        """rules_lead_s: the grasp just published leads from now; one that is not the rules' joins them, so that it has a place of its own."""
        rs = self._rules_set
        if kind.startswith('rule '):
            self._lead = (rs[0], int(kind.split()[1]), t)
            return
        p, R = self._pub_poses[0][i] - self._rules_sh, self._pub_poses[1][i]
        self._rules_set = (rs[0], rs[1], np.vstack([rs[2], p]), np.concatenate([rs[3], R[None]]))
        self._rules_told, self._lead = self._rules_set, (rs[0], len(rs[2]), t)
        self.get_logger().info(f'rules_mode: {kind} leads: the rules\' grasps refused for {self.rules_lead_s:.1f} s')

    def _object_there(self, t):
        """rules_object_still_m: the object of this frame lies on the decided cloud, where it was."""
        ref = getattr(self, '_rules_ref', None)
        if self.rules_object_still <= 0. or not self.rules_track_freeze or ref is None or getattr(self, '_obj_frame_t', None) != t:
            return False
        if not self.GR.same_place(getattr(self, '_obj_frame', None), ref[0], self.rules_object_still):
            return False
        self._object_still_t = t
        return True

    def _palm_move(self, d):
        """A grasp republished between two decisions does not follow a palm that moved without its object."""
        t = self.palms[-1][0] if self.palms else -np.inf
        return np.zeros(3) if self.rules_object_still > 0. and t - self._object_still_t <= 0.5 else super()._palm_move(d)

    def _rules_unpublished(self, t, decision_t):
        """Retry a fully rejected set, never a set already in use by the wrist."""
        return (self.rules_retry > 0.0 and t - decision_t >= self.rules_retry
                and getattr(self, 'last_published_frame', -np.inf) < decision_t)

    def _rules_actions(self, obj, ctx, cv, A):
        """rules_mode: the rules' best grasps as actions (None without a hand).
        11/12 night, the user's notes on the real-perception twin (RT1): the box taken obliquely ("from above on the short side it
        was easy"), the bottle closed at its middle on the hand, the D405 pressing on a finger. The logs: the choice jumped every
        second (box: tilt 75/45/15 deg, width 1.4-5.9 cm: each D405 view measures it differently) and the hand = every depth point
        within 15 cm of the palm, object points outside the mask included (from above looked blocked). Now:
          - the hand = the skeleton's bones (radius + rules_bone_margin_m for the tracker's error) + the depth points within
            rules_skin_m of a bone (its skin), nothing else;
          - decided once (the user: "from the standoff the grasp is decided once"): after rules_settle_s of fused views, then kept
            and moved with the palm; computed again only if the palm moves > rules_redo_m from where it was decided (a new offer);
          - every decision dumped (rules_dump_dir) to replay it offline."""
        hp = self._frame_palm()
        if hp is None:
            self._rules_why('no palm for this frame')
            return None
        t, palm, _n = hp
        # The base node clears this field at the start of every frame. Even a
        # cached decision needs the current bones for the final collision checks.
        missing_side = self._skeleton_now is None and abs(_n[2]) < 0.5
        retry = False
        delay = getattr(self, 'rules_cross_delay', 0.0)
        if self.rules_cross_view and delay > 0.0:
            # A displaced D405 skeleton can persist for a whole offer. Only
            # recover after sustained disagreement, never across offers.
            if not 0 <= t - getattr(self, '_rules_seen_t', -np.inf) <= self.rules_gap:
                self._off_palm_since = None
            skel = self._skeleton_now
            if skel is not None:
                distance = np.min(np.linalg.norm(np.vstack(skel) - palm, axis=1))
                if distance <= self.rules_skel_palm:
                    self._off_palm_since = None
                elif getattr(self, '_off_palm_since', None) is None:
                    self._off_palm_since = t
            since = getattr(self, '_off_palm_since', None)
            retry = since is not None and t - since >= delay
        self._bones_d455 = False
        missing_any = self._skeleton_now is None and getattr(self, 'rules_cross_any', False)
        if len(ctx) and (self.rules_cross_view and (missing_side or retry) or missing_any):
            matched = self._cross_view_skeleton(t, self._hand_frame, palm)
            if matched is None and (missing_side or missing_any) and getattr(self, 'rules_d455_bones', 0.0) > 0.0:
                matched = self._d455_only_skeleton(t, palm)
                self._bones_d455 = matched is not None
            if matched is not None:
                self._skeleton_now = matched
                self.get_logger().info('rules_mode: D455 bones matched to the D405 hand mask', throttle_duration_sec=1.0)
        rs = self._rules_set
        # 12/12 night (RTc): a decision lived on into the next offer when the hand came back near the same place (the box's grasp
        # used on the bottle): no object view for rules_gap_s -> a new offer, decided again
        if t - getattr(self, '_rules_seen_t', -1e9) > self.rules_gap:
            if rs is not None:
                self.get_logger().info(f'rules_mode: decided again: no object view for {t - self._rules_seen_t:.2f} s')
            rs = self._rules_set = None
            self._hollow = self._hollow_since = None
            self._rules_views = []
        if getattr(self, 'rules_side_policy_delay', -1.) >= 0.:
            if abs(_n[2]) >= .5 or rs is not None:
                self._rules_side_since = None
            elif (getattr(self, '_rules_side_since', None) is None
                  or not 0. <= t - getattr(self, '_rules_seen_t', -np.inf) <= self.rules_gap):
                self._rules_side_since = t
        self._rules_seen_t = t
        if rs is not None and self._rules_unpublished(t, rs[0]):
            self.get_logger().info('rules_mode: no pose published, retrying from a new view')
            rs = self._rules_set = None
            self._rules_views = []
        if rs is not None and np.linalg.norm(palm - rs[1]) > self.rules_redo and self._object_there(t):
            self.get_logger().info(f'rules_mode: the palm {100 * float(np.linalg.norm(palm - rs[1])):.1f} cm away, the object where it was: kept',
                                   throttle_duration_sec=1.0)
        elif rs is not None and np.linalg.norm(palm - rs[1]) > self.rules_redo:
            self.get_logger().info(f'rules_mode: decided again: the palm moved {100 * float(np.linalg.norm(palm - rs[1])):.1f} cm')
            rs = self._rules_set = None
        elif rs is not None and getattr(self, 'rules_redo_bad', False):
            if self._redo_for == rs[0]:
                self.get_logger().info(f'rules_mode: decided again: no grasp the evaluator approves for {self.rules_bad_s:.1f} s')
                rs = self._rules_set = None
            else:   # the last views, ready for a new decision
                of = getattr(self, '_obj_frame', None)
                if of is not None and len(of):
                    self._rules_views = [v for v in getattr(self, '_rules_views', []) if 0.0 <= t - v[0] <= self.rules_settle] + [(t, palm.copy(), of, getattr(self, '_hand_frame', None))]
        if rs is None:
            # 12/12 night (RTb dumps: the box from one D405 view, gated, 11.0 x 6.1 cm = the true 11 x 6; the fused views 11.7 x 8.7:
            # fusion moves old points with the palm but does not turn them): the views of the last rules_settle_s, the decision on
            # the most complete one (most points), moved with the palm, once the palm has stayed within rules_still_m over the window
            of = getattr(self, '_obj_frame', None)
            if of is not None and len(of):
                self._rules_views = [v for v in getattr(self, '_rules_views', []) if 0.0 <= t - v[0] <= self.rules_settle] + [(t, palm.copy(), of, getattr(self, '_hand_frame', None))]
            views = getattr(self, '_rules_views', [])
            if not views or t - views[0][0] < 0.8 * self.rules_settle:
                self._rules_why('still looking (views over less than the settle time)')
                return None   # still looking
            fixed = (self.rules_object_still > 0. and max(np.linalg.norm(v[1] - palm) for v in views) > self.rules_still
                     and all(self.GR.same_place(v[2], views[-1][2], self.rules_object_still) for v in views[:-1]))
            if fixed:
                self._object_still_t = t   # the views need no shift: the palm moved, not the object
            if not fixed and max(np.linalg.norm(v[1] - palm) for v in views) > self.rules_still:
                self._rules_why(f'the palm moves {100 * max(np.linalg.norm(v[1] - palm) for v in views):.1f} cm in the window')
                return None   # the hand is still moving
            self._rules_settled_t = t   # rules_mix: the hand has settled; if no grasp follows, the policy's candidates are the fallback
            # 12/12 (DG2, the ball: 0 hand points from the mask): the view with the most object points was the one whose hands mask
            # was missing (nothing taken off) -> with rules_hands_mask, only views that have one, when there are any
            hv = [v for v in views if len(v) > 3 and v[3] is not None] if self.rules_hands_mask else []
            best = max(hv or views, key=lambda v: len(v[2]))
            if self.rules_now_frac > 0. and (hv or views)[-1][0] == t and len((hv or views)[-1][2]) >= self.rules_now_frac * len(best[2]):
                best = (hv or views)[-1]   # 23/12: the view of the moment, when nearly as complete: nothing to move
            obj = best[2] + (0. if fixed else palm - best[1])
            if self.rules_lock_view and best[0] < t:   # 23/12: grasp_rules.lock_to_view: on the points seen now, not only by the palm
                e_ = self.GR.lock_to_view(obj, of)
                if e_ is not None:
                    obj = obj + e_
                self.get_logger().info('rules_mode: cloud locked to the view of the moment, ' + ('no' if e_ is None else f'{1000 * float(np.linalg.norm(e_)):.0f} mm'))
            true_ = self._oracle_cloud() if getattr(self, 'oracle', None) is not None else None
            obj = obj if true_ is None else true_
            obj = obj[::max(1, len(obj) // 2000)]   # the rules take ~2 s on 1500 points
            skel = self._skeleton_now
            if skel is None:
                self._rules_why('no D405 skeleton')
                return None
            a_, b_ = np.asarray(skel[0], float), np.asarray(skel[1], float)
            # 12/12 night (RTc: 'hand 457 / 488 mm', 138 hand points, no skin): a D405 skeleton far from the tracker's palm is not
            # this hand -> wait for a good one rather than decide as if there were no hand
            if np.min(np.linalg.norm(np.vstack([a_, b_]) - palm, axis=1)) > self.rules_skel_palm:
                self.get_logger().info('rules_mode: the D405 skeleton is off the palm, waiting', throttle_duration_sec=1.0)
                return None
            H = [a_ + s_ * (b_ - a_) for s_ in np.linspace(0.0, 1.0, 6)]
            alone = getattr(self, '_bones_d455', False)
            r = [np.full(len(a_), HG.BONE_R + self.rules_bone_margin + (self.rules_d455_bones_margin if alone else 0.0))] * len(H)
            if len(ctx) and not alone:
                skin = ctx[HG.seg_dist(ctx, a_, b_).min(1) < HG.BONE_R + self.rules_skin]
                if len(skin) < self.rules_min_skin:
                    # 12/12 night (RTe: 'hand 438 / 251 / 174 mm' from 66 bone samples and no skin: a skeleton with no depth around it
                    # is not where the hand is) -> wait for a skeleton that sits on the hand's surface
                    self.get_logger().info(f'rules_mode: only {len(skin)} depth points on the skeleton, waiting', throttle_duration_sec=1.0)
                    return None
                H.append(skin)
                r.append(np.zeros(len(skin)))
            hf = best[3] if len(best) > 3 else None
            if hf is not None and len(hf):
                hf = hf + (0. if fixed else palm - best[1])
                hf = hf[::max(1, len(hf) // 600)]
                H.append(hf)   # 12/12: the hands mask's skin of the same view
                r.append(np.zeros(len(hf)))
                self._rules_hand_px = len(hf)
            H, r = np.vstack(H), np.concatenate(r)
            if _n[2] > 0.6 and self.rules_palm_cut > 0.0:
                # 12/12: palm up -> the mask's ring on the palm (same height as the object's bottom: the depth gate keeps it) widened
                # the box 6 -> 8.8 cm. Object points within rules_palm_cut_m of the palm skin (tracker palm + SKIN_M) go, if most stay
                above = (obj - (palm + HP.SKIN_M * _n)) @ _n > self.rules_palm_cut
                if above.sum() >= 0.5 * len(obj):
                    obj = obj[above]
            self._rules_d455_n = 0
            if self.rules_d455:
                try:
                    Q = self._d455_points(obj, palm, _n, (a_, b_), t)   # obj is moved to the palm of now: the D455 of now
                except Exception as ex_:   # noqa: BLE001  (TF not there yet)
                    self.get_logger().warn(f'rules_mode: D455 points: {ex_}', throttle_duration_sec=5.0)
                    Q = np.zeros((0, 3))
                if len(Q):
                    hb = palm + HP.SKIN_M * _n
                    self._rules_d455_n = len(Q)
                    self._rules_d455_h = (float(((obj - hb) @ _n).min()), float(((Q - hb) @ _n).min()))
                    obj = np.vstack([obj, Q])
            obj = self._main_piece(obj)
            opening = None
            if self.rules_hollow_s > 0.:
                seen_ = self.GR.find_opening(obj)
                if seen_ is None and self._hollow is not None:
                    opening = self.GR.follow_opening(obj, self._hollow)
                self._hollow = seen_ or opening or self._hollow
                if self._hollow is not None:
                    self.get_logger().info('rules_mode: hollow object, ' + ('its rim seen' if seen_ else 'its rim followed' if opening else 'rim not found now')
                                           + f', radius {100 * self._hollow[1]:.1f} cm', throttle_duration_sec=1.0)
            low = ((self.rules_mid_tilt or self.rules_low_tilt_w > 0.) and _n[2] >= .6 and len(obj) > 0
                   and np.ptp(obj @ _n) <= .08 and not self.GR.standing(obj, H))
            C = self.GR.sphere_grasps(obj, H, r, reach=True, preopen=False) if self.rules_sphere else []
            if not C:
                C = self.GR.candidates(obj, H, r, reach=True, preopen=False, upright=self.rules_upright,
                                       aligned=self.rules_face_w > 0. and (_n[2] >= 0.6 or self.rules_face_any),
                                       rim_reserve=self.rules_rim_reserve if _n[2] >= .6 else 0.,
                                       rim_lean_deg=self.rules_rim_lean, mid_tilt=low and self.rules_mid_tilt, opening=opening)
            if getattr(self, 'rules_body', False) and _n[2] >= .6 and self._hollow is None:
                body_ = self.GR.body_grasps(obj, H, r, base=palm + HP.SKIN_M * _n)
                n_ = len(body_)
                body_ = [c for c, ok in zip(body_, self._body_lets(body_, t, obj, H, r)) if ok]
                self.get_logger().info(f"rules_mode: a standing round body: {sum(c['kind'] == 'body' for c in body_)} grasps across it, {sum(c['kind'] == 'lid' for c in body_)} from above, {n_ - len(body_)} refused by the live checks", throttle_duration_sec=1.0)
                C = C + body_
            # The fingers can open across the housing during release even
            # when the original grasp was clear of all the closed fingers.
            margin = self.rules_release_margin if _n[2] < self.rules_release_nz else self.rules_palm_release_margin
            if margin > 0.:
                raw = HG.hand_frame_at(self, t)
                sweep = self.GR.release_sweep(raw[1], _n) if raw is not None and abs(raw[0] - t) <= 0.15 else None
                if sweep is None:
                    # 22/12 diag: no D455 hand, an old one, or one whose landmarks do not give the palm's axes (fists)
                    self.stats['no hand for release' if raw is None else 'old hand for release' if abs(raw[0] - t) > 0.15
                               else 'odd hand for release'] = self.stats.get('no hand for release' if raw is None else 'old hand for release'
                                                                             if abs(raw[0] - t) > 0.15 else 'odd hand for release', 0) + 1
                    self._rules_why('waiting for the thumb and palm landmarks')
                    return None
                radius = HG.BONE_R + margin
                C = [c for c in C if self.GR.release_clear(c['p'], c['R'], sweep, radius)]
            if self.rules_flat_tilt > 0. and _n[2] >= .6 and np.ptp(obj @ _n) <= .065:
                # A switch from the rim to a lateral grasp can swing the
                # wrist towards the giver. Keep low objects accessible from above.
                steep = C
                C = [c for c in C if c['tilt'] <= self.rules_flat_tilt]
                if not C and self.rules_flat_far > self.rules_flat_tilt:
                    out = np.array([palm[0], palm[1], 0.])
                    out /= max(float(np.linalg.norm(out)), 1e-9)
                    C = [c for c in steep if c['tilt'] <= self.rules_flat_far
                         and c['R'][:2, 2] @ out[:2] >= 0.7 * max(float(np.linalg.norm(c['R'][:2, 2])), 1e-9)]
            if self.rules_far_end > 0. and _n[2] < .6 and len(obj) > 20 and C:
                ax_ = self.GR.box_axes(obj)
                ext_ = np.ptp((obj - obj.mean(0)) @ ax_.T, axis=0)
                if ext_[0] >= 0.08 and ext_[0] >= 2.5 * ext_[1]:
                    u_ = ax_[0] * (1. if (obj.mean(0) - palm) @ ax_[0] >= 0. else -1.)
                    along_ = np.array([float((c['p'] - palm) @ u_) for c in C])
                    far_ = [c for c, a_ in zip(C, along_) if a_ >= self.rules_far_end]
                    if not far_:
                        cut_ = np.percentile(along_, 67.)
                        far_ = [c for c, a_ in zip(C, along_) if a_ >= cut_]
                    self.get_logger().info(f'rules_mode: long object on its side: {len(far_)} of {len(C)} grasps >= '
                                           f'{100 * self.rules_far_end:.0f} cm from the palm along it', throttle_duration_sec=1.0)
                    C = far_
            if self.rules_min_close > 0. and C:
                C = [c for c in C if c['width'] >= self.rules_min_close] or C
            if self.rules_side_max_tilt > 0. and _n[2] < .6 and len(obj) > 20 and C:
                ax2_ = self.GR.box_axes(obj)
                if float(np.ptp((obj - obj.mean(0)) @ ax2_.T, axis=0).min()) >= 0.02:
                    C = [c for c in C if c['tilt'] <= self.rules_side_max_tilt] or C
            if self.rules_min_width_frac > 0. and len(obj) > 20 and C:
                axes = self.GR.box_axes(obj)
                floor = self.rules_min_width_frac * float(np.ptp((obj - obj.mean(0)) @ axes.T, axis=0).min())
                C = [c for c in C if c['kind'] not in ('box', 'across') or c['width'] >= floor] or C
            if self.rules_lift_margin > 0.:
                C = [c for c in C if self.GR.lift_clear(c['p'], c['R'], H, r, self.rules_lift_margin)]
            if self.rules_closing_margin > 0. and _n[2] < self.rules_closing_nz:
                # The open jaws can straddle a finger that the D455 landmarks
                # miss. Apply the same sweep to the D405 bones and skin.
                for c in C:
                    gap = self.GR.closing_clearance(c['p'], c['R'], H, r)
                    c['clear'] = min(c['clear'], gap)
                C = [c for c in C if c['clear'] >= self.rules_closing_margin]
            thin_ = self.GR.thin_side(obj) if self.rules_thin_reach and _n[2] < 0.6 else None
            if thin_ is not None and C and self.palm_approach < np.pi:
                A_ = np.array([c['R'][:, 2] for c in C])
                side_ = HG.palm_side_ok(A_, _n, self.palm_approach - self.rules_palm_inside, self.palm_top_deg) | (np.abs(A_ @ _n) < np.sin(np.radians(20.)))
                C = [c for c, k in zip(C, side_) if k] or C
            elif self.rules_palm_filter and C and self.palm_approach < np.pi and _n[2] < self.rules_palm_nz:
                # A shortlist made entirely of candidates vetoed at publication
                # can stall FOLLOW for the full duration of an offer.
                C = self._palm_lets(C, _n)
            if self.rules_side_low and not C and _n[2] < .6 and margin > 0. and len(obj) > 20:
                C = self._side_low(obj, H, r, sweep, HG.BONE_R + margin, _n)
            if self.rules_fingers_w > 0.0 or self.rules_fingers_min > 0.0:
                # wrist -> middle knuckle: the D405 skeleton of this frame, else the tracker's 21 points (13/12: in the twin F5 / FF5 the
                # D405 points were mostly not there at the decision, and the rule never acted)
                f_ = np.full(3, np.nan)
                for kp_ in (getattr(self, '_kp_now', None), (HG.hand_frame_at(self, t) or (None, None))[1]):
                    if kp_ is not None and np.isfinite(kp_[[0, 9]]).all():
                        f_ = kp_[9] - kp_[0]
                        break
                f_ = f_ - (f_ @ _n) * _n                                          # in the palm's plane
                if np.isfinite(f_).all() and np.linalg.norm(f_) > 0.03:
                    f_ = f_ / np.linalg.norm(f_)
                    for c in C:
                        c['along'] = float(abs(c['R'][:, 1] @ f_))
                    if self.rules_fingers_min > 0.0:
                        keep = [c for c in C if c['along'] < np.cos(np.radians(self.rules_fingers_min))]
                        self.get_logger().info(f'rules_mode: {len(C) - len(keep)} of {len(C)} candidates close within '
                                               f'{self.rules_fingers_min:.0f} deg of the fingers' + ('' if keep else ': all, kept'))
                        C = keep if keep else C
            top_ = []
            if (self.rules_flat_top and _n[2] >= .6 and len(obj) > 20 and float(np.ptp(obj @ _n)) <= 0.025):
                # the fingertips 3 mm over the object's underside (the palm): the pads' lowest 1 cm goes past the TCP. No crude reach
                # sphere here (it threw away every straight-down grasp 65 cm out): the reach factor from the IK below ranks them
                oc_ = obj.mean(0); F_ = obj - np.outer((obj - oc_) @ _n, _n)
                ev_, V_ = np.linalg.eigh(np.cov((F_ - oc_).T))
                b8_ = self.GR.boxes(0.08)[1]; tip_ = b8_[0][2] + b8_[1][2]
                po_ = self.GR.PREOPEN; self.GR.PREOPEN = 0.010
                try:
                    for i_ in np.argsort(ev_)[::-1][:2][::-1]:          # the short side first
                        y_ = V_[:, i_] - (V_[:, i_] @ _n) * _n; y_ /= np.linalg.norm(y_); x_ = np.cross(y_, -_n)
                        L_, zall_ = (obj - oc_) @ x_, (obj - oc_) @ (-_n)
                        for s_ in (0.0, -0.0075, 0.0075):
                            m_ = np.abs(L_ - s_) < 0.0105
                            if m_.sum() < 8:
                                continue
                            yy_, zz_ = (obj[m_] - oc_) @ y_, zall_[m_]
                            w_ = float(np.ptp(yy_))
                            if w_ > self.GR.MAX_OPEN:
                                continue
                            zb_ = float(np.percentile(zall_, 98))
                            pm_ = oc_ + s_ * x_ + 0.5 * (yy_.max() + yy_.min()) * y_ - zb_ * _n     # on the underside, mid slice
                            rad_ = pm_ - np.array([0., 0., pm_[2]]); rad_ -= (rad_ @ _n) * _n
                            sx_ = 1. if x_ @ rad_ >= 0. else -1.
                            # the arm cannot hold the tool vertical 65-78 cm out: lean toward the robot (about the closing axis, the
                            # pads still on the same two faces) where the object is thick enough for the lower pad corner's rise
                            thick_ = float(np.ptp(zall_))
                            for tl_ in (0., 15., 25.):
                                st_, ct_ = np.sin(np.radians(tl_)), np.cos(np.radians(tl_))
                                if tl_ > 0. and (abs(x_ @ rad_) < 0.5 * np.linalg.norm(rad_) or thick_ - 0.003 - 0.0105 * st_ < 0.005):
                                    continue
                                a_ = -ct_ * _n + st_ * sx_ * x_; a_ /= np.linalg.norm(a_); xt_ = np.cross(y_, a_)
                                p_ = pm_ + (0.003 + 0.0105 * st_) * _n - tip_ * a_
                                self.GR.add(obj, oc_, p_, a_, xt_, y_, w_, 0., H, r, False, True, 0., 'flattop', False, top_)
                finally:
                    self.GR.PREOPEN = po_
                if margin > 0. and sweep is not None:
                    top_ = [c for c in top_ if self.GR.release_clear(c['p'], c['R'], sweep, HG.BONE_R + margin)]
                top_ = sorted(top_, key=lambda c: (c['off'] > 0.004, -min(c['clear'], 0.008), c['width']))[:6]
                self.get_logger().info(f'rules_mode: flat object on the palm: {len(top_)} straight-down grasps through the middle',
                                       throttle_duration_sec=1.0)
            over_ = []
            if (self.rules_flat_over > 0. and _n[2] >= .6 and len(obj) > 20 and len(H) > 20
                    and float(np.ptp(obj @ _n)) <= 0.025):
                from scipy.spatial import cKDTree
                flat2 = lambda X: X - np.outer(X @ _n, _n)
                d_ = cKDTree(flat2(H)).query(flat2(obj))[0]
                S_ = obj[d_ > self.rules_flat_over]
                if len(S_) >= 30 and float(np.ptp(flat2(S_), axis=0).max()) >= 0.015:
                    oc_ = S_.mean(0)
                    a0_ = flat2((palm - oc_)[None])[0]
                    if np.linalg.norm(a0_) > 1e-3:
                        a0_ /= np.linalg.norm(a0_)
                        b0_ = np.cross(_n, a0_)
                        for az_ in np.radians([-30., -15., 0., 15., 30.]):
                            a_ = np.cos(az_) * a0_ + np.sin(az_) * b0_
                            self.GR.across(S_, oc_, a_, _n.copy(), H, r, True, False, 0., 'over', over_)
                    if margin > 0. and sweep is not None:
                        over_ = [c for c in over_ if self.GR.release_clear(c['p'], c['R'], sweep, HG.BONE_R + margin)]
                    over_ = sorted(over_, key=lambda c: (-c['clear'], c['off']))[:4]
                    self.get_logger().info(f'rules_mode: flat object sticking out of the hand: {len(S_)} points out, {len(over_)} '
                                           'level grasps on that part', throttle_duration_sec=1.0)
            if self._hollow is not None:   # rules_hollow_s: on the rim, or not yet
                rim_ = [c for c in C if c['kind'] == 'rim']
                if rim_:
                    C, self._hollow_since = rim_, None
                else:
                    self._hollow_since = t if self._hollow_since is None else self._hollow_since
                    if t - self._hollow_since < self.rules_hollow_s:
                        self._rules_why('hollow object, no grasp on its rim fits: looking again')
                        return None
            state = self._reach_state
            # The latest joints can postdate the camera image. Freshness
            # concerns the robot at decision time, not the image timestamp.
            now = self.get_clock().now().nanoseconds * 1e-9
            fresh = state is not None and 0.0 <= now - state[0] <= 0.25
            R_now = self._reach.tcp_rotation(state[1]) if fresh and self.rules_turn_w > 0.0 else None
            weights = dict(self.GR.W, along=self.rules_fingers_w, turn=self.rules_turn_w, face=self.rules_face_w)
            if low and self.rules_low_tilt_w > 0.:
                weights['tilt'] = self.rules_low_tilt_w
            if self.rules_pad_offset_w > 0.:
                weights['pad_offset'] = self.rules_pad_offset_w
                for c in C:
                    if c['kind'] in ('box', 'across'):
                        offset = self.GR.pad_offset(obj, c['p'], c['R'])
                        c['pad_offset'] = offset if offset is not None else .025
            if self.rules_middle_w > 0.:
                weights['middle'] = self.rules_middle_w
            C = self.GR.ranked(C, weights, R_now)
            path_margin = getattr(self, 'rules_path_margin', 0.)
            if path_margin > 0.:
                # Check in rank order until the shortlist is filled. A second
                # ranking or sort needs the complete list of safe candidates.
                safe = (c for c in C if self.GR.path_clear(c['p'], c['R'], H, r, obj, path_margin))
                C = list(safe) if self.rules_upright or getattr(self, 'rules_adaptive', False) else safe
            if self.rules_upright:
                C.sort(key=lambda c: (c['clear'] < self.GR.HAND_PREFER, c['kind'] != 'upright'))
            if self.rules_depth > 0.:   # 22/12: the deeper twin of a shallow grasp first, where the hand leaves room
                C = self.GR.deepest(list(C), self.rules_depth, self.rules_depth_clear)
            reached_ = False
            if thin_ is not None and fresh:
                C = list(C)
                near_ = self._reachable(C, state[1])
                self.get_logger().info(f'rules_mode: thin object held on its side: the arm reaches {len(near_)} grasps')
                if near_:
                    C, reached_ = near_, True
            body_ = []
            if getattr(self, 'rules_body', False):
                C = list(C)
                near_axis = [[c for c in C if c['kind'] == k and c['clear'] >= self.rules_body_clear] for k in ('body', 'lid')]
                if self.rules_body_varied:
                    body_ = [c for L_, n_ in zip(near_axis, (2 * self.rules_k // 5, self.rules_k // 5)) for c in self.GR.varied(L_, n_)]
                else:
                    body_ = [c for L_ in near_axis for c in self.GR.shortlist(L_, self.rules_k // 3, self.rules_unique)]
            pick = body_ + self.GR.shortlist([c for c in C if c['kind'] not in ('body', 'lid')] if body_ else C, self.rules_k - len(body_), self.rules_unique)
            if over_:
                pick = list(pick) + over_
                self._palm_side_level_ok = time.monotonic()      # the live palm-side guard lets level grasps by (grasp_pose_base)
            if top_:
                pick = top_ + list(pick)
            adaptive = self.rules_adaptive and fresh and self.rules_reach_w > 0.
            if adaptive:
                # Deduplicate the union before IK. R_now is already included
                # in the 'turn' cost attached to each candidate above.
                ad = self.GR.ranked(C, self.GR.ad_weights(weights))
                extra = self.GR.shortlist(ad, self.rules_k, self.rules_unique)
                pick = self.GR.shortlist(pick + extra, 2 * self.rules_k, self.rules_unique)
            # Rank once per decision, never per frame. Keep the hand-clearance
            # priority and GQ5 veto, including when no local IK solution is found.
            if pick and self.rules_reach_w > 0.0 and fresh:
                factors = self._reach.factors(state[1], [c['p'] for c in pick], [c['R'] for c in pick])
                for candidate, factor in zip(pick, factors):
                    candidate['reach'] = factor
                weights['reach'] = self.rules_reach_w
                if adaptive:
                    recent = {v[0]: v for v in (hv or views) if 0. <= t - v[0] <= self.rules_settle}
                    clouds = [points[::max(1, len(points) // 1600)] + (0. if fixed else palm - centre)
                              for _, centre, points, _ in list(recent.values())[-3:]]
                    pick = self.GR.adaptive_order(pick, weights, clouds, self.rules_k)
                else:
                    pick = self.GR.ranked(pick, weights)
                    if self.rules_depth > 0.:
                        pick = self.GR.deepest(pick, self.rules_depth, self.rules_depth_clear)
                self.get_logger().info(f"rules_mode: selected reach factor {pick[0]['reach']:.2f} of {len(pick)} poses")
            elif pick and self.rules_reach_w > 0.0:
                age = None if state is None else round(now - state[0], 3)
                self.get_logger().info(f'rules_mode: no fresh joints for reach ranking (age {age} s)')
            if body_:
                pick = self.GR.body_first(pick, self.rules_body_clear)
            if pick and getattr(self, 'rules_edge', 0.) > 0.:
                first = pick[0]
                n_top = len(top_) if top_ else 0   # the flat objects' own grasps stay first
                pick = list(pick[:n_top]) + self.GR.edges_last(pick[n_top:], obj, self.rules_edge)
                if pick[0] is not first:
                    self.get_logger().info('rules_mode: a grasp of the body put before one of the edge')
            if pick and self.rules_in_range and getattr(self, '_obs_now', None) is not None:
                # 23/12: the grasps go out through the policy's action, clipped at OFFSET_M (5 cm) a side from the cloud's centre: 5 % of
                # them, on long objects, came back up to 6.5 cm from where they were decided: after the others, or not at all
                cv_, A_ = self._obs_now[1:]
                near_ = [c for c in pick if np.abs((np.asarray(c['p']) - cv_) @ A_).max() <= 0.96 * RL.OFFSET_M]
                if len(near_) < len(pick):
                    self.get_logger().info(f'rules_mode: {len(pick) - len(near_)} of {len(pick)} grasps too far from the centre, left out')
                    pick = near_
            if getattr(self, 'rules_angle', None) is not None and len(pick) > 1 and getattr(self, '_obs_now', None) is not None:
                from franka_experiments.utils.angle_net import squarest_first
                n_top = len(top_) if top_ else 0
                rest = list(pick[n_top:])
                if rest and not n_top:
                    good = self.rules_angle.good(*self._obs_now, [c['p'] for c in rest], [c['R'] for c in rest])
                    order = squarest_first([c.get('kind') for c in rest], [c['clear'] for c in rest], good, self.rules_angle_enough,
                                           self.rules_angle_gain, self.GR.HAND_PREFER)
                    self.get_logger().info(f'rules_mode: angle {good[0]:.2f}' + (f' -> {good[order[0]]:.2f}, another grasp first' if order[0] else ''))
                    pick = [rest[i] for i in order]
            if pick and getattr(self, 'rules_shift_net', None) is not None:
                from franka_experiments.utils.grasp_shift import shift
                pick, mv_ = shift(pick, lambda P_, R_: self.rules_shift_net.middle(obj, H, P_, R_), lambda p_, B_, o_: self.GR.hand_clearance(p_, B_, H, r, o_),
                                  lambda p_, B_, o_: self.GR.object_free(p_, B_, obj, o_), self.GR.HAND_PREFER)
                self.get_logger().info(f'rules_mode: shift {1000 * mv_[0]:+.0f} mm the first, {int((mv_ != 0).sum())} of {len(pick)} moved')
            if self.rules_dump:
                try:
                    os.makedirs(self.rules_dump, exist_ok=True)
                    np.savez_compressed(os.path.join(self.rules_dump, f'{time.time():.2f}.npz'), obj=obj, H=H, r=r, t=t, kind=np.array([str(c.get('kind')) for c in pick]), palm=palm, normal=_n, obj_frame=getattr(self, '_obj_frame', np.zeros((0, 3))),
                                        p=np.array([c['p'] for c in pick]), R=np.array([c['R'] for c in pick]), d455_n=getattr(self, '_rules_d455_n', 0),
                                        **({'sweep': sweep} if margin > 0. else {}))
                except OSError:
                    pass
            if not pick:
                self.get_logger().info('rules_mode: no grasp fits (too far, or nothing between the fingers and the hand)', throttle_duration_sec=2.0)
                return None
            self._rules_set = rs = (t, palm.copy(), np.array([c['p'] for c in pick]), np.array([c['R'] for c in pick]))
            flat_ = (self.rules_flat_trust > 0. and _n[2] >= .6 and len(obj) > 20 and float(np.ptp(obj @ _n)) <= 0.025)
            self._rules_flat = (rs, np.array([1. if c.get('kind') == 'flattop' else c['clear'] for c in pick])) if flat_ else None
            self._rules_motion = self.GR.rule_motion_cost(pick) if self.rules_motion_w > 0. and self.rules_keep_published else None
            self._rules_ref = (obj[::max(1, len(obj) // 800)].copy(), palm.copy())   # 12/12 rules_track: the decided cloud, at the palm of the decision
            self._rules_shift = (t, np.zeros(3), palm.copy())
            if self.rules_thin_side:
                th_ = self.GR.thin_side(obj) if _n[2] < 0.6 else None
                self._thin = None if th_ is None else (t, th_)
            self._body_R = np.array([c['R'] for c in pick if c.get('kind') == 'body']).reshape(-1, 3, 3)
            self._level_for = t if len(self._body_R) or reached_ else None
            self._thin_reached = t if reached_ else None
            self._rc = (t, H, r, [])   # by the decision's time: a grasp of the policy that leads joins the same decision (_rules_set made again)
            self.get_logger().info(f"rules_mode: decided {len(pick)} grasps, the first {pick[0]['kind']} tilt {pick[0]['tilt']:.0f} deg width "
                                   f"{100 * pick[0]['width']:.1f} cm hand {1000 * pick[0]['clear']:.0f} mm, from {len(obj)} object / "
                                   f"{len(H)} hand points" + (f" ({self._rules_hand_px} from the hands mask, {getattr(self, 'hands_cut', 0)} object px cut so far"
                                   + (f", D455 {self._rules_d455_n} points, lowest over the palm D405 {100 * self._rules_d455_h[0]:.1f} / D455 {100 * self._rules_d455_h[1]:.1f} cm" if self.rules_d455 and getattr(self, '_rules_d455_n', 0) else (', D455 0 points' if self.rules_d455 else ''))
                                   + (f", track ok {getattr(self, 'track_ok', 0)} / off {getattr(self, 'track_bad', 0)}" if self.rules_track else '')
                                   + (f", colour: {getattr(self, 'color_cut', 0)} px cut, separation {getattr(self, 'color_sep', float('nan')):.2f}, {getattr(self, 'color_skip', 0)} frames too alike" if self.rules_color else '') + ")" if self.rules_hands_mask else ''))
            self._rules_hand_px = 0
        if getattr(self, 'rules_recentre', 0.) > 0.:
            self._recentre(t, rs)
        if getattr(self, '_level_for', None) == rs[0]:
            self._palm_side_level_ok = time.monotonic()   # rules_body: level, at the middle of a solid standing on the open palm (grasp_pose_base)
        sh_ = self._rules_sh = self._rules_track(t, palm, rs)
        if getattr(self, 'antic_dir', ''):   # 23/12: the twin's record only: how far the decided grasps are moved now
            with open(os.path.join(self.antic_dir, 'traccia.csv'), 'a') as f_:
                f_.write(','.join(f'{v:.5f}' for v in (t, rs[0], *sh_, *(palm - rs[1]), *rs[2][0], *cv)) + '\n')
        return RL.action_of_batch(rs[2] + sh_, rs[3], cv, A)

    def _recentre(self, t, rs):
        """rules_recentre_m: the decided grasps to the middle of the object as the views after the decision see it, never onto the hand."""
        kept = getattr(self, '_rc', None)
        if kept is None or kept[0] != rs[0] or self._pose is None or getattr(self, '_obj_frame_t', None) != t or t <= rs[0]:
            return
        _, H, r, V = kept
        V.append(self._obj_frame[::max(1, len(self._obj_frame) // 800)])
        del V[:-self.rules_recentre_n]
        moved = []
        for p, R in zip(rs[2], rs[3]):   # rs is changed in place: whoever holds this decision sees the same grasps
            if (p - self._pose[1]) @ R[:, 2] < self.rules_recentre_from:
                continue
            d = self.GR.recentre(p, R, V, self.rules_recentre_n, self.rules_recentre_min, self.rules_recentre)
            if d and self.GR.hand_clearance(p + d * R[:, 1], R, H, r) >= min(self.GR.HAND_PREFER, self.GR.hand_clearance(p, R, H, r)):
                p += d * R[:, 1]
                moved.append(d)
        if moved:
            V.clear()   # the next correction, if any, from new views only
            self.get_logger().info(f'rules_mode: {len(moved)} of {len(rs[2])} grasps brought to the middle, the first {1000 * moved[0]:+.0f} mm, '
                                   f'{t - rs[0]:.2f} s after the decision')

    def _side_low(self, obj, H, r, sweep, radius, normal):
        """19/12: level or rising grasps across the object, clear of the opening fingers and on the palm's side (rules_side_low)."""
        out, ctr, z = [], obj.mean(0), np.array([0., 0., 1.])
        full, self.GR.FULL_SLICE = self.GR.FULL_SLICE, False
        try:
            for el in np.radians([0., 20., 40.]):
                for az in np.radians(np.arange(0., 360., 30.)):
                    h = np.array([np.cos(az), np.sin(az), 0.])
                    a = np.cos(el) * h + np.sin(el) * z
                    for y in (np.cross(z, h), np.cross(a, np.cross(z, h))):
                        self.GR.across(obj, ctr, a, y / np.linalg.norm(y), H, r, True, False, 0., 'low', out)
        finally:
            self.GR.FULL_SLICE = full
        out = [c for c in out if self.GR.release_clear(c['p'], c['R'], sweep, radius)]
        if out and self.rules_palm_filter and self.palm_approach < np.pi:
            ok = HG.palm_side_ok(np.array([c['R'][:, 2] for c in out]), normal, self.palm_approach, self.palm_top_deg)
            out = [c for c, k in zip(out, ok) if k]
        return out

    def _antic_record(self, ra, obs, cv, A):
        """GRASP_SIM_ANTIC_DUMP: the frames before a rules decision and the decision itself (one file per decision)."""
        frame = self._frame_palm()
        if frame is None:
            return
        t, palm = frame[0], frame[1]
        if ra is None or not len(ra) or self._rules_set is None:
            self._antic_buf = [b for b in self._antic_buf if 0. <= t - b[0] <= 3.0]
            self._antic_buf.append((t, np.asarray(obs, np.float32).copy(), np.asarray(cv, np.float64).copy(),
                                    np.asarray(A, np.float64).copy(), np.asarray(palm, np.float64).copy()))
            return
        rs = self._rules_set
        if self._antic_done is rs or not self._antic_buf:
            return
        self._antic_done = rs
        self._antic_n += 1
        b = self._antic_buf
        np.savez_compressed(os.path.join(self.antic_dir, f'a{self._antic_n:05d}.npz'),
                            t=np.array([x[0] for x in b]), obs=np.stack([x[1] for x in b]), cv=np.stack([x[2] for x in b]),
                            A=np.stack([x[3] for x in b]), palm=np.stack([x[4] for x in b]),
                            t_dec=rs[0], palm_dec=rs[1], p=rs[2], R=rs[3], obs_dec=np.asarray(obs, np.float32),
                            cv_dec=np.asarray(cv, np.float64), A_dec=np.asarray(A, np.float64))
        self.get_logger().info(f'antic: dump {self._antic_n} ({len(b)} frames before the decision, {len(rs[2])} rule grasps)')
        self._antic_buf = []

    def _antic_due(self):
        """policy_antic_after_s: True once the rules have been undecided long enough with the palm in the same place."""
        if self.antic_after_s <= 0.:
            return True
        f = self._frame_palm()
        if f is None:
            return False
        t, palm = f[0], f[1]
        w = self._antic_wait
        if w is None or t < w[0] or np.linalg.norm(palm - w[1]) > self.antic_zone_m:
            self._antic_wait = (t, palm)
            return False
        if t - w[0] < self.antic_after_s:
            return False
        self.get_logger().info(f'antic: the rules are undecided for {t - w[0]:.1f} s with the hand in the offer', throttle_duration_sec=1.)
        return True

    def _fill_due(self):
        """rules_policy_fill_after_s: True once nothing has been published for that long with the palm in the same place."""
        if self.policy_fill_after <= 0.:
            return True
        f = self._frame_palm()
        if f is None:
            return False
        t, palm = f[0], f[1]
        w = self._fill_wait
        if (w is None or t < w[0] or np.linalg.norm(palm - w[1]) > self.antic_zone_m
                or getattr(self, 'last_published_frame', -np.inf) > w[0]):
            self._fill_wait = (t, palm)
            return False
        if t - w[0] < self.policy_fill_after:
            return False
        self.get_logger().info(f'fill: the rules\' grasps rejected for {t - w[0]:.1f} s: the policy\'s follow them', throttle_duration_sec=1.)
        return True

    def _policy_fill(self, acts, kinds, obs, cv, A, up):
        """rules_policy_fill: the policy's grasps to append after the rules' (at most rules_policy_fill_k)."""
        out = []
        if self.policy_fill in ('antic', 'both') and self.antic_net is not None:
            with torch.no_grad():
                pa_ = self.antic_net.proposals(torch.as_tensor(obs[None]))[0].numpy()[:self.antic_k]
            out += list(pa_)
        if self.policy_fill in ('base', 'both'):
            out += [a for a, k in zip(acts, kinds) if k == 'policy'][:self.policy_fill_k]
        if up and out:
            out = list(np.asarray(out)[RL.palm_approach_ok_batch(RL.grasp_poses(np.asarray(out), cv, A)[1])])
        if out:
            self.stats['fill frames'] = self.stats.get('fill frames', 0) + 1
        return out[:self.policy_fill_k + self.antic_k]

    def _antic_vote(self, ra, obs, cv, A):
        """rules_antic_prior: reorder the decided rules once, at the decision (the stored decision too, so it stays)."""
        k = min(self.rules_antic_top, len(ra))
        with torch.no_grad():
            pa = self.antic_net.proposals(torch.as_tensor(obs[None]))[0].numpy()[:self.antic_k]
        Pa, Ra = RL.grasp_poses(pa, cv, A)
        Pr, Rr = RL.grasp_poses(np.asarray(ra[:k]), cv, A)
        dp = np.linalg.norm(Pr[:, None] - Pa[None], axis=2) / 0.02
        da = np.degrees(np.arccos(np.clip(np.einsum('ri,ai->ra', Rr[:, :, 2], Ra[:, :, 2]), -1., 1.))) / 15.
        d = (dp + da).min(1)
        if d[0] <= self.rules_antic_prior or not (d[1:] <= 1.).any():
            return ra
        j = 1 + int(np.argmin(d[1:]))
        order = [j] + [i for i in range(len(ra)) if i != j]
        rs = self._rules_set
        self._rules_set = (rs[0], rs[1], rs[2][order], rs[3][order])
        self._antic_seen = self._rules_set
        self._rules_motion = None   # computed for the old order
        self.stats['antic votes'] = self.stats.get('antic votes', 0) + 1
        self.get_logger().info(f'antic: the policy moves rule {j} first (distance {d[j]:.1f} vs {d[0]:.1f} of the first)')
        return np.asarray(ra)[order]

    def _mix_fallback(self):
        """rules_mix: the hand settled on this frame (or just before) and the rules returned no grasp."""
        frame = self._frame_palm()
        return (frame is not None and self._rules_settled_t is not None and self._rules_set is None
                and 0. <= frame[0] - self._rules_settled_t <= 0.3)

    def _mix_arbitrate(self, ids, ranked, q, acts, cv, A):
        """rules_mix: the best accepted non-rule grasp leads only if it beats the best accepted rule by rules_mix_delta."""
        k = self._rules_n
        rules = [i for i in ids if i < k]
        others = [i for i in ids if i >= k]
        frame = self._frame_palm()
        if not others or frame is None:
            self._mix_last = None
            return ids, ranked
        pw, Rw = RL.grasp_poses(np.asarray([acts[i] for i in others]), cv, A)
        best = int(np.argmax(q[others]))
        need = self.rules_mix_delta
        if self._mix_last is not None:
            p0, R0 = self._mix_last
            near = (np.linalg.norm(pw - (frame[1] + p0), axis=1) < 0.02) & ((Rw[:, :, 2] @ R0[:, 2]) > np.cos(np.radians(15.)))
            if near.any():   # the grasp that led on the last frame: a little less is needed to keep it
                j = int(np.flatnonzero(near)[np.argmax(q[np.asarray(others)[near]])])
                if q[others[j]] >= q[others[best]] - 1e-6 or q[others[j]] >= q[others[best]] - self.rules_mix_keep:
                    best, need = j, need - self.rules_mix_keep
        if rules and q[others[best]] < q[rules[0]] + need:
            self._mix_last = None
            return ids, ranked
        lead = others[best]
        order = [lead] + [i for i in ids if i != lead]
        self._mix_last = (pw[best] - frame[1], Rw[best])
        self.stats['mix: policy leads'] = self.stats.get('mix: policy leads', 0) + 1
        self.get_logger().info(f'rules_mix: a policy grasp leads ({q[lead]:.2f} vs best rule '
                               f'{q[rules[0]] if rules else float("nan"):.2f})', throttle_duration_sec=1.0)
        return order, np.minimum.accumulate(q[order]) - 1e-5 * np.arange(len(order))

    def _rules_why(self, why):
        """12/12 diag: why the rules have not decided yet (counted, logged every 2 s)."""
        c = self._why_count = getattr(self, '_why_count', {})
        c[why.split(' (')[0].split(' 0')[0][:40]] = c.get(why.split(' (')[0].split(' 0')[0][:40], 0) + 1
        self.get_logger().info(f'rules_mode: not decided: {why} (so far {c})', throttle_duration_sec=2.0)

    def _oracle_start(self):
        sys.path.append('/ros2_ws/src/grasp_sim')
        import scene
        from std_msgs.msg import String
        from tf2_msgs.msg import TFMessage
        self.oracle = {'name': None, 'pose': None, 'pts': {}, 'ref': None}

        def tf(m):
            for x in m.transforms:
                if x.child_frame_id == 'grasp_sim_object':
                    p, q = x.transform.translation, x.transform.rotation
                    self.oracle['pose'] = (np.array([p.x, p.y, p.z]), scene.quat_matrix([q.w, q.x, q.y, q.z]))

        def points(name):
            P, rng = [scene.object_points(name, 2000)], np.random.default_rng(1)
            for kind, size, pos, quat, _ in scene.OBJECTS[name]['parts']:
                if kind == 'cylinder':   # object_points leaves the two ends open
                    a, rad = rng.uniform(0, 2 * np.pi, 600), size[0] * np.sqrt(rng.uniform(0, 1, 600))
                    ends = np.c_[rad * np.cos(a), rad * np.sin(a), size[1] * rng.choice([-1., 1.], 600)]
                    P.append(ends @ scene.quat_matrix(quat).T + np.asarray(pos, float))
            P = np.vstack(P)
            return P[rng.permutation(len(P))[:2000]]
        self.oracle['points'] = points
        self.create_subscription(TFMessage, '/tf', tf, 50)
        self.create_subscription(String, '/grasp_sim/held', lambda m: self.oracle.update(name=m.data), 10)
        self.get_logger().warn('GRASP_SIM_ORACLE_CLOUD: the rules see the TRUE object (diagnosis only)')

    def _oracle_cloud(self):
        o = self.oracle
        if o is None or not o['name'] or o['pose'] is None:
            return None
        if o['name'] not in o['pts']:
            o['pts'][o['name']] = o['points'](o['name'])
        p, R = o['pose']
        o['ref'] = p.copy()
        return o['pts'][o['name']] @ R.T + p

    def _rules_track(self, t, palm, rs):
        """How far the decided grasps move now. Without rules_track: as the palm (the D455 tracker, ~1 cm of noise). 12/12 (twin RT5-RT8:
        the failed closes 3-6 cm off the object's centre, after a finger push): rules_track: as the OBJECT the D405 sees now - this
        frame's object points registered on the decided cloud (translation only, trimmed nearest neighbours, 6 iterations, started from
        the palm's displacement), accepted within rules_track_max_m of the palm's; with no view now (the D405 too close, no mask) the
        last registered shift + the palm's motion since then."""
        dpalm = palm - rs[1]
        if not self.rules_track or getattr(self, '_rules_ref', None) is None:
            return dpalm
        if getattr(self, 'oracle', None) is not None and self.oracle['ref'] is not None:
            return self.oracle['pose'][0] - self.oracle['ref']
        ref, _ = self._rules_ref
        t0, sh0, palm0 = getattr(self, '_rules_shift', (t, dpalm, palm))
        if getattr(self, 'rules_track_freeze', False):   # 23/12 (twin, 2527 frames: 0.40 / 1.17 cm off (p50 / p90) left where decided, 0.73 / 2.24 registered);
            return np.zeros(3)        # a hand that really moves is decided again (rules_redo)
        if getattr(self, 'rules_track_still', False):   # 23/12: grasp_rules.still_shift
            now_ = getattr(self, '_obj_frame', None) if getattr(self, '_obj_frame_t', None) == t else None
            sh, seen = self.GR.still_shift(ref, now_, sh0, palm - palm0)
            if seen:
                self._rules_shift = (t, sh, palm.copy())
            return sh
        cur = getattr(self, '_obj_frame', None)
        if cur is not None and len(cur) >= 60 and getattr(self, '_obj_frame_t', None) == t:
            from scipy.spatial import cKDTree
            # each point of this (partial) view to its nearest in the decided cloud (the view is a part of the object; the other way
            # round the unseen part pulls: offline on the RT5-RT8 dumps, 1.2 cm shifts + 1 cm palm noise: 15 -> 6 mm median, the
            # other way 9 mm), trimmed (the farthest 20 % out), median residual, 12 iterations
            tree = cKDTree(ref)
            c_ = cur[::max(1, len(cur) // 600)]
            sh = sh0 + (palm - palm0)
            if self.rules_track_prior and 0. < t - t0 <= 0.15 and np.linalg.norm(sh0 - dpalm) <= self.rules_track_max:
                # A partially hidden palm can jitter along an otherwise still
                # planar face. Start ICP at the location that explains more
                # of the current D405 view, bounding the effect of mask noise.
                distances = tree.query(c_[None] - np.stack((sh0, sh))[:, None, :])[0]
                stationary, moving = np.mean(np.minimum(distances, .012) ** 2, axis=1)
                if stationary < moving:
                    sh = sh0
            keep = np.zeros(0, bool)
            for _ in range(12):
                d, i = tree.query(c_ - sh)
                keep = d <= max(0.006, float(np.percentile(d, 80)))
                if keep.sum() < 30:
                    break
                sh = sh + np.median((c_ - sh - ref[i])[keep], axis=0)
            if float(np.linalg.norm(sh - dpalm)) <= self.rules_track_max and keep.sum() >= 30:
                self._rules_shift = (t, sh, palm.copy())
                self.track_ok = getattr(self, 'track_ok', 0) + 1
                return sh
            self.track_bad = getattr(self, 'track_bad', 0) + 1
        return sh0 + (palm - palm0)

    @staticmethod
    def _main_piece(P, link=0.012):
        """The largest group of points linked within link (12/12: the mask's stray bits and fused leftovers off the object)."""
        if len(P) < 30:
            return P
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        from scipy.spatial import cKDTree
        pairs = cKDTree(P).query_pairs(link, output_type='ndarray')
        if not len(pairs):
            return P
        _, lab = connected_components(coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(len(P), len(P))),
                                      directed=False)
        return P[lab == np.bincount(lab).argmax()]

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
        self._multiview_hand = None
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
        if self.max_close_frac > 0.0 or self.min_obj_depth > 0.0:
            zr_ = depth[r8 > 0]
            close = float(np.mean(~(zr_ > 0.07))) if zr_.size else 0.0
            zv_ = zr_[zr_ > 0.07]
            near_ = self.min_obj_depth > 0.0 and zv_.size > 0 and float(np.median(zv_)) < self.min_obj_depth
            src = getattr(self, 'source', None)
            if (near_ or (self.max_close_frac > 0.0 and close > self.max_close_frac)) and src is not None:
                age = self.get_clock().now().nanoseconds * 1e-9 - HG.stamp(src[0])
                if age < 0.8 * self.propagate_s:
                    self.close_frames = getattr(self, 'close_frames', 0) + 1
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
        if self.rules_mode and in_obj.any():
            # 12/12 (twin with the detector-like masks: the box's cloud 18 x 11 x 8 cm instead of 11 x 6 x 3.5): the mask's border
            # pixels take the depth of what is behind them (palm, fingers, background) and stretch the cloud along the view. The
            # depth of the mask's core (eroded rules_core_px) gates the rest: border pixels > rules_gate_m outside it -> context
            core = cv2.erode(region.astype(np.uint8), np.ones((2 * self.rules_core + 1,) * 2, np.uint8)) > 0
            zc = depth[core]
            zc = zc[zc > 0.07]
            if len(zc) >= 50:
                lo, hi = np.percentile(zc, [2, 98])
                in_obj &= (z > lo - self.rules_gate) & (z < hi + self.rules_gate)
        self._hand_frame = None
        if self.rules_mode and self.rules_hands_mask:
            hm = self._hands_mask_at(depth.shape)
            if hm is not None:
                hmd = cv2.dilate(hm.astype(np.uint8), np.ones((2 * self.rules_hands_dil + 1,) * 2, np.uint8)) > 0 if self.rules_hands_dil > 0 else hm
                on_h = hmd[vv, uu]
                self.hands_cut = getattr(self, 'hands_cut', 0) + int((in_obj & on_h).sum())
                in_obj &= ~on_h
                self._hand_frame = P[hm[vv, uu]]   # the seen skin (this frame)
                if self.rules_color and rgb is not None:
                    in_obj = self._color_refine(rgb, region, locals().get('core'), hm, vv, uu, in_obj)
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
        self._obj_frame = obj   # 12/12: this frame's object points alone (rules_mode dumps: fused vs single view)
        self._obj_frame_t = (self._stamp.sec + 1e-9 * self._stamp.nanosec) if getattr(self, '_stamp', None) is not None else None
        if getattr(self, 'frame_dump', '') and self._obj_frame_t is not None:   # record: n int32, t float64, n x 3 int16 (0.1 mm)
            v_ = obj[::max(1, len(obj) // 400)]
            with open(self.frame_dump, 'ab') as f_:
                f_.write(np.int32(len(v_)).tobytes() + np.float64(self._obj_frame_t).tobytes() + np.round(1e4 * v_).astype(np.int16).tobytes())
        if self.rules_mode and getattr(self, 'rules_multiview', False):
            self._match_hand_depth(self._obj_frame_t, obj)
        if self.fuse_s > 0.0:
            obj = self._fused(obj)
        self._mark('context')
        obs, cv, A = RL.observation(obj, ctx, self.rng)
        self._obs_now = (obs, cv, A)
        with torch.no_grad():
            if self.multimodal:
                props = self.net.proposals(torch.as_tensor(obs[None]))[0].numpy()
                props[:, :3] *= self.policy_offset / RL.OFFSET_M  # the offset range the policy was trained on
                mu = props[0]
                acts = list(RL.candidates(props, self.rng, self.n_candidates)) if self.gq5 or self.gq is not None else list(props)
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
            self._side_tall = False
            if self.side_v2:
                s2 = list(self._side_candidates(obs, cv, A, palm_z))
                acts, kinds = s2 + acts, ['side'] * len(s2) + kinds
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
        self._rules_n = 0
        self._mix_silent = False
        self._antic_frame = False
        if self.rules_mode:
            ra = self._rules_actions(obj, ctx, cv, A)
            if self.antic_dir:
                self._antic_record(ra, obs, cv, A)
            if (ra is not None and len(ra) and self.antic_net is not None and self.rules_antic_prior > 0.
                    and self._rules_set is not None and self._antic_seen is not self._rules_set):
                self._antic_seen = self._rules_set
                ra = self._antic_vote(ra, obs, cv, A)
            if ra is not None and len(ra):
                self._antic_wait = None
                if self.rules_mix:   # the rules first, then this frame's policy candidates (and, below, the remembered ones)
                    acts, kinds, n_rim = list(ra) + list(acts), ['rule'] * len(ra) + list(kinds), 0
                else:
                    fill = self._policy_fill(acts, kinds, obs, cv, A, up) if self.policy_fill and self._fill_due() else []
                    acts, kinds, n_rim = list(ra) + fill, ['rule'] * len(ra) + ['fill'] * len(fill), 0
                self._rules_n = len(ra)
            elif self.rules_mix and self._mix_fallback():
                self.get_logger().info('rules_mix: the rules found no grasp on the settled hand: policy candidates under live checks',
                                       throttle_duration_sec=1.0)
                self.stats['mix fallback frames'] = self.stats.get('mix fallback frames', 0) + 1
            elif self.rules_wait and self.antic_net is not None and self._antic_due():
                with torch.no_grad():
                    pa_ = self.antic_net.proposals(torch.as_tensor(obs[None]))[0].numpy()[:self.antic_k]
                if up:
                    pa_ = pa_[RL.palm_approach_ok_batch(RL.grasp_poses(pa_, cv, A)[1])]
                if not len(pa_):
                    return None
                acts, kinds, n_rim = list(pa_), ['antic'] * len(pa_), 0
                self._antic_frame = True
                self.stats['antic frames'] = self.stats.get('antic frames', 0) + 1
                self.get_logger().info('antic: the rules have not decided: the anticipated grasps are scored', throttle_duration_sec=0.5)
            elif self.rules_wait and self.rules_mix:
                self._mix_silent = True   # scored and remembered, not published
            elif self.rules_wait:
                if not self._side_policy_ready():
                    return None
                self.get_logger().info('side offer: evaluating RU proposals under live checks', throttle_duration_sec=1.)
        if self.extra is not None and not self._rules_n:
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
        # TemporalMemory scales new proposals by 1/lockn. It never increments the count
        # of a rule tracked by _rules_track, only that of its separate palm-relative copy.
        # Apply memory during approach and score the fixed, object-relative rules directly.
        if self.tmem is not None and (not self._rules_n or self.rules_mix):
            t_fp = self._frame_palm()
            ma = self.tmem.candidates(None if t_fp is None else t_fp[1], cv, A, RL,
                                      t_fp[0] if t_fp is not None else time.monotonic())
            if len(ma):
                acts, kinds = list(acts) + list(ma), list(kinds) + [f'memory:{k_}' for k_ in self.tmem.origins(len(ma))]
                t_n_mem = len(ma)
        gq_score = None
        if not self.gq5 and self.gq is None:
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
                        bad = ~feasible_tcp(_P, *RL.grasp_poses(np.asarray(cands), cv, A), self.camera_bounds)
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
            q_eval = np.array(gq_score, dtype=np.float64)   # the evaluator alone, before the preferences below
            own = None
            if self.side_bonus > 0.0 and len(kinds) == len(gq_score):
                # 11/12 (the user's rule, as rim_bonus for the cup): a side_v2 grasp (or its CEM refinement) the evaluator does not
                # reject (>= side_min_score) gets side_bonus: offline on the twin's can bag gq5d5 gave them 0.25-0.33, never the best
                sk = np.array([k in ('side', 'cem side') for k in kinds])
                gq_score = np.asarray(gq_score, dtype=np.float64).copy()
                gq_score[sk] += self.side_bonus * (gq_score[sk] >= self.side_min_score)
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
            if self.tmem is not None and not self._rules_n:
                gq_score = self.tmem.update(gq_score, t_i_mem0, t_n_mem, acts, cv, A, RL,
                                            None if t_fp is None else t_fp[1], t_fp[0] if t_fp is not None else time.monotonic(),
                                            hand, kinds=kinds if len(kinds) == len(acts) else None)
            elif self.tmem is not None and self.rules_mix and len(acts) > self._rules_n:
                # rules_mix at a standstill: the memory sees only the policy's part (the rules keep their own tracking)
                k_ = self._rules_n
                q_ = np.asarray(gq_score, dtype=np.float64).copy()
                q_[k_:] = self.tmem.update(q_[k_:], t_i_mem0 - k_, t_n_mem, list(acts)[k_:], cv, A, RL,
                                           None if t_fp is None else t_fp[1], t_fp[0] if t_fp is not None else time.monotonic(),
                                           hand, kinds=list(kinds)[k_:] if len(kinds) == len(acts) else None)
                gq_score = q_
            if self.side_only and up and getattr(self, '_side_tall', False):
                # 11/12 (the user: "offered this high, from above is hard: from the side, the robot's side"): a tall object on an
                # upturned palm -> only flat approaches (within 20 deg of the horizontal, remembered ones included), the others x 0.01;
                # after the memory's update, which rescored the remembered grasps
                flat = np.abs(RL.grasp_poses(np.asarray(acts), cv, A)[1][:, :, 2] @ RL.Z) < np.sin(np.radians(20.0))
                gq_score = np.where(flat, gq_score, np.asarray(gq_score, dtype=np.float64) * 0.01)
            if self.stable is not None and t_fp is not None and len(acts):
                ps_, Rs_ = RL.grasp_poses(np.asarray(acts), cv, A)
                bonus = None
                if self.tier_rule:
                    pz_ = float(self.palms[-1][1][2] + HP.SKIN_M * (palm[2] / max(np.linalg.norm(palm), 1e-9))) if (up and self.palms) else 0.0
                    tiers, _, _ = RL.grasp_tiers(RL._obj_points(obs, cv, A), pz_, Rs_, up, self.canon_deg)
                    bonus = self.tier_bonus * np.array([1.0, 0.5, 0.0])[tiers]
                o_ = self.stable.order(gq_score, ps_, Rs_, t_fp[1], t_fp[0], bonus)
                gq_score = self.stable.rescore(gq_score, o_)
                self.get_logger().info(f'stable_choice: {self.stable.switches} changes of family so far', throttle_duration_sec=10.0)
            elif self.canon_min >= 0.0 and self.tier_rule and len(acts):
                Rg = RL.grasp_poses(np.asarray(acts), cv, A)[1]
                palm_z_t = float(self.palms[-1][1][2] + HP.SKIN_M * (palm[2] / max(np.linalg.norm(palm), 1e-9))) if (up and self.palms) else 0.0
                tiers, standing, dims = RL.grasp_tiers(RL._obj_points(obs, cv, A), palm_z_t, Rg, up, self.canon_deg)
                gq_score = np.asarray(gq_score, dtype=np.float64).copy()
                cap = None
                for t in (0, 1, 2):
                    sel = tiers == t
                    if cap is not None:
                        gq_score[sel] = np.minimum(gq_score[sel], cap)
                    good_t = sel & (gq_score >= self.canon_min)
                    if good_t.any():
                        cap = float(gq_score[good_t].max()) - 1e-3 if cap is None else min(cap, float(gq_score[good_t].max()) - 1e-3)
                self.get_logger().info(f'tier_rule: standing {standing}, h {dims[0] * 100:.1f} cm, sides {dims[1] * 100:.1f} / '
                                       f'{dims[2] * 100:.1f} cm; tier 0 best {gq_score[tiers == 0].max() if (tiers == 0).any() else -1:.2f}',
                                       throttle_duration_sec=5.0)
            elif self.canon_min >= 0.0 and len(acts):
                apz = RL.grasp_poses(np.asarray(acts), cv, A)[1][:, :, 2] @ RL.Z
                cd = np.radians(self.canon_deg)
                can = (-apz >= np.cos(cd)) | (np.abs(apz) <= np.sin(cd))
                gq_score = np.asarray(gq_score, dtype=np.float64)
                if (can & (gq_score >= self.canon_min)).any():
                    best_c = float(gq_score[can].max())
                    gq_score = np.where(can, gq_score, np.minimum(gq_score, best_c - 1e-3))
            if self._mix_silent:
                return None   # rules_mix while the hand moves: the memory is updated, nothing is published
            if self._rules_n:
                n_r = self._rules_n
                if getattr(self, 'rules_body_score', 0.) > 0. and len(self._body_R) and len(q_eval) == len(gq_score):
                    gq_score, q_eval = self._trust_body(gq_score), self._trust_body(q_eval)
                if self.rules_others_min > 0. and len(q_eval) == len(gq_score):
                    gq_score = np.array(gq_score, dtype=np.float64)
                    gq_score[n_r:][q_eval[n_r:] < self.rules_others_min] = -1.
                if self.rules_thin_side and self._thin is not None and self._thin[0] == self._rules_set[0] and len(gq_score) == len(acts) > n_r:
                    gq_score = np.array(gq_score, dtype=np.float64)
                    gq_score[~self.GR.same_side(RL.grasp_poses(np.asarray(acts), cv, A)[1], self._thin[1], n_r)] = -1.
                if self._thin_reached is not None and self._thin_reached == self._rules_set[0] and len(gq_score) == len(acts) > n_r:
                    gq_score = np.array(gq_score, dtype=np.float64)
                    gq_score[n_r:] = -1.
                if getattr(self, '_rules_told', None) is not self._rules_set:
                    self._rules_told = self._rules_set
                    self.get_logger().info('rules_mode: the evaluator on the rules\' grasps: ' + ' '.join(f'{q:.2f}' for q in q_eval[:n_r])
                                           + f'; {int((np.asarray(gq_score)[n_r:] >= self.rules_min).sum())} others of {len(gq_score) - n_r} accepted')
                q_all = np.asarray(gq_score, dtype=np.float64).copy()
                previous = self._rules_pick if getattr(self, '_rules_pick_for', None) is self._rules_set else None
                if self.rules_keep_published:
                    last = self._published_rule
                    previous = last[1] if last is not None and last[0] == self._rules_set[0] else None
                ids, gq_score = self.GR.accepted_grasps(gq_score, self.rules_min, self._rules_n, previous,
                                                       quality_weight=self.rules_quality_w, motion_cost=self._rules_motion,
                                                       motion_weight=self.rules_motion_w)
                if (not ids and self.rules_keep_min > 0. and previous is not None and 0 <= previous < self._rules_n
                        and np.isfinite(q_all[previous]) and q_all[previous] >= self.rules_keep_min):
                    ids, gq_score = [int(previous)], np.array([self.rules_min])
                    self.stats['rules kept'] = self.stats.get('rules kept', 0) + 1
                    self.get_logger().info(f'rules_mode: the published grasp kept (evaluator {q_all[previous]:.2f} < {self.rules_min:.2f})',
                                           throttle_duration_sec=0.5)
                fl_ = self._rules_flat
                if not ids and fl_ is not None and fl_[0] is self._rules_set and len(fl_[1]) >= self._rules_n:
                    keep_ = [i for i in range(self._rules_n) if fl_[1][i] >= self.rules_flat_trust]
                    if keep_:
                        self.get_logger().info(f'rules_mode: flat object on the palm, taken as the box lying on it: {len(keep_)} rule '
                                               f'grasps >= {1000 * self.rules_flat_trust:.0f} mm from the seen hand kept over the '
                                               'evaluator', throttle_duration_sec=1.0)
                        self.stats['flat trusted'] = self.stats.get('flat trusted', 0) + 1
                        ids = keep_
                        gq_score = np.maximum(np.minimum.accumulate(np.nan_to_num(np.asarray(gq_score, np.float64)[ids], nan=self.rules_min)),
                                              self.rules_min) - 1e-5 * np.arange(len(ids))
                if not ids:
                    # 20/12: why the rules' grasps die (the flat objects on the palm: decided, never published)
                    qr_ = np.asarray(q_all[:self._rules_n], dtype=np.float64)
                    self.get_logger().info(f'rules_mode: the evaluator vetoes all {self._rules_n} rule grasps (best '
                                           f'{np.nanmax(qr_) if len(qr_) and np.isfinite(qr_).any() else float("nan"):.2f} < '
                                           f'{self.rules_min:.2f})', throttle_duration_sec=0.5)
                    self.stats['rules vetoed'] = self.stats.get('rules vetoed', 0) + 1
                    return None
                if self.rules_mix:
                    ids, gq_score = self._mix_arbitrate(ids, gq_score, q_all, acts, cv, A)
                held = len(q_eval) == len(q_all) and self._rules_held(q_eval[:n_r])
                if self.rules_good > 0. and len(q_eval) == len(q_all):
                    ids, gq_score = self.GR.good_first(ids, q_all, q_eval, n_r, self.rules_good, self.rules_good_any, held)
                L_ = self._lead
                if (self.rules_bad_s > 0. and len(q_eval) == len(q_all)
                        and self._gives_way([i for i in ids if i < n_r] if held else ids, q_eval, self._rules_seen_t)):
                    L_ = None
                if (self.rules_lead_s > 0. and L_ is not None and L_[0] == self._rules_set[0] and L_[1] < n_r
                        and 0. <= self._rules_seen_t - L_[2] <= self.rules_lead_s):
                    k_ = ids.index(L_[1]) if L_[1] in ids else None
                    ids, gq_score = [L_[1]], np.array([self.rules_min if k_ is None else gq_score[k_]], dtype=np.float64)
                if not self.rules_keep_published:
                    self._rules_pick_for, self._rules_pick = self._rules_set, ids[0]
                kinds = [f'rule {i}' if i < n_r else k for i, k in enumerate(kinds)]
                acts, widths, kinds = ([values[i] for i in ids] for values in (acts, widths, kinds))
                if (self.rules_true_score or self.rules_bad_s > 0.) and len(q_eval) == len(q_all):
                    own = np.asarray(q_eval, dtype=np.float64)[ids]
            threshold = self.min_quality
            if self.rules_mode and self.rules_wait and not self._rules_n:
                threshold = max(threshold, self.rules_min)
            if threshold > 0.0:
                good = gq_score >= threshold
                if not good.any():
                    self.get_logger().info(f'no grasp published: best evaluator score {gq_score.max():.2f} < '
                                           f'{threshold:.2f}', throttle_duration_sec=1.0)
                    return None
                acts, widths, gq_score = [a for a, k in zip(acts, good) if k], [w for w, k in zip(widths, good) if k], gq_score[good]
                kinds = [c for c, k in zip(kinds, good) if k]
                own = own[good] if own is not None else None
                if self._rules_n and self.rules_keep_published:
                    ids = np.asarray(ids)[good]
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
            if k != getattr(self, '_kind_last', None):   # 22/12: who proposed the grasp the arm goes to
                self._kind_last = k
                self.get_logger().info(f'choice origin: {k} ({float(np.max(score)):.2f})')
            if self.side_v2:   # 11/12: how the side_v2 candidates fare against the frame's best (diagnosis)
                sk = np.array([c == 'side' for c in kinds])
                ss = getattr(self, '_side_stats', [])
                if sk.any():
                    ss.append((float(np.max(score[sk])), float(np.max(score))))
                self._side_stats = ss
            if now - self._kind_t > 10.0:
                self._kind_t = now
                self.get_logger().info('first choice by origin: ' + ', '.join(f'{a} {b}' for a, b in sorted(self._kind_n.items())))
                ss = getattr(self, '_side_stats', [])
                if ss:
                    S = np.array(ss)
                    self.get_logger().info(f'side_v2: {len(S)} frames with side candidates; best side score p50 {np.median(S[:, 0]):.2f} '
                                           f'p90 {np.percentile(S[:, 0], 90):.2f}, frame best p50 {np.median(S[:, 1]):.2f}; side best of the '
                                           f'frame {float(np.mean(S[:, 0] >= S[:, 1])):.2f}')
                    self._side_stats = []
        if self.dump_dir:
            self._ndump += 1
            if self._ndump % self.dump_every == 0:
                self._pending_dump = (obs, cv, A, acts, gq_score, widths, up, R, t_cam)
                self._pending_kinds = list(kinds)   # 11/12: which generator made each candidate (dumped as 'kinds')
        self._pub_kinds, self._pub_poses = list(kinds), (pw, Rw)
        rows['src'] = np.arange(len(acts))   # which candidate, through every mask (publish logs whose grasp went out)
        body_ = {f'rule {i}' for i in self._body_rules()} if getattr(self, 'rules_body', False) and self._rules_n else ()
        self._known_src = np.array([j for j, k in enumerate(kinds) if k in body_], int)
        if gq_score is not None and own is not None and len(own) == len(acts):
            rows['own'] = own
        if self._rules_n and self.rules_keep_published:
            # Follow the rule through every mask, including asynchronous publication.
            rows['rule'] = np.column_stack((np.full(len(ids), self._rules_set[0]), ids))
        return {k: np.asarray(val, dtype=np.float64 if k in ('R', 'rule') else np.float32) for k, val in rows.items()}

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
            if self.closing_wrist_radius <= 0.0:
                self.check_open_w = 0.0
            HG.HAND_GAP = RL.PALM_GAP if self.palm_rule else HP.PALM_UP_GAP  # 5 mm from the skin ~ bone radius + 5 mm
            self.clearance, self.finger_clearance = HP.PALM_UP_LM, HP.PALM_UP_SURFACE
        HG.HAND_GAP += self.extra_gap
        self.best_pick = None
        try:
            best = HG.GraspPoseNode.publish(self, depth_msg, pose, g, *rest)
            if best is not None and 'src' in g and int(g['src'][best]) < len(getattr(self, '_pub_kinds', [])):
                k_ = self._pub_kinds[int(g['src'][best])]
                self._pub_n = getattr(self, '_pub_n', {})
                self._pub_n[k_.split()[0]] = self._pub_n.get(k_.split()[0], 0) + 1
                if self.rules_bad_s > 0. and 'own' in g and self._rules_n and self._rules_set is not None:
                    self._judge_published(float(g['own'][best]), self._rules_seen_t)
                if self.rules_lead_s > 0. and self._rules_n and self._rules_set is not None:
                    self._lead_goes_on(k_, int(g['src'][best]), self._rules_seen_t)
                if k_ != getattr(self, '_pub_last', None):
                    self._pub_last, no_ = k_, ''
                    if self._rules_n and k_ != 'rule 0' and self._pub_kinds[0] == 'rule 0':
                        i_ = np.flatnonzero(np.asarray(g['src']) == 0)
                        no_ = '; rule 0 refused by ' + (HG.REFUSED_BY[self._why[i_[0]]] or 'the order' if len(i_) else 'the filter before the checks')
                    self.get_logger().info(f'published: {k_} (score {float(g["score"][best]):.2f}){no_}')
            if best is not None and 'rule' in g:
                decision, rule = g['rule'][best]
                self._published_rule = (decision, int(rule))
            return best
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
