"""RTMW whole-body pose behind MediaPipe Pose's interface (its landmark types), for human_tracker.

RTMW (Jiang et al. 2024, rtmlib, the model of Federico's hand_tracker) predicts the 133
COCO-WholeBody keypoints of a person box in one pass: body, feet, face and 21 points per
hand. MediaPipe Pose has no fingers: its "index" landmark (19/20, what human_tracker calls
index) lies on the knuckles, 9.2 cm (p50) short of the fingertip on the bags
(replays/tracking_rtmw_0212/RESULTS.md). Here landmark 19/20 carries RTMW's index FINGERTIP
(hand keypoint 8) and 15/16 the wrist of its hand model (keypoint 0: 0.7 cm from the hand
references against 2.1 cm of the body wrist), so the hand capsule of human_distance runs
wrist -> fingertip and nothing after the tracker changes.

process(rgb) returns an object with pose_landmarks (a MediaPipe NormalizedLandmarkList of 33
landmarks, None without a person), reset() makes the next frame look for the person again
(PoseRedetector), close() frees the sessions.

Person boxes as rtmlib's PoseTracker: YOLOX-tiny every det_every frames, in between the boxes
of the last keypoints. Of the people found, the one tracked so far (nearest to its last
torso centre); a new one is taken only with a human score (face + best hand) >= min_human,
the largest first: the robot seen as a person scores low on face and hands. reset() drops the
tracked one and detects again on the next frame, as MediaPipe's reset; reject_frames > 0 also
keeps the place it was at out of the choice that long. Off by default: the validator calls a
real person "not a person" too (background check, a replay started with the person in the
scene), and keeping that place out lost the person for 25-56 % of the frames on the bags.

Scores are not visibilities: an occluded elbow or wrist keeps 0.46-0.81 (p10-p90, where
MediaPipe gives < 0.3), a visible one 0.74-0.89 (p10-p50). visibility = (score - score_low) /
(score_high - score_low), clipped: with 0.4 / 0.9 (human_params.yaml) the tracker's 0.4 keeps
a score of 0.6 and its 0.6 engages at 0.7. The depth checks still have to catch what remains
(human_validation check_occlusion and out_of_reach, ArmMeasurer.index_gap_m for the fingertip).

The runtime (onnxruntime-gpu, its CUDA libraries, rtmlib) and the models are in /opt/rtmw (the
image's RTMW layer, Dockerfile), out of the image's site-packages: that folder goes first on this
process's sys.path, before anything imports onnxruntime.

Ported from kuka-thales on 7/12/2026 (robot-tested there 3/12: latency 44 vs 72 ms against
MediaPipe Pose, hand jumps > 10 cm 5 vs 12 /min).
"""

import os
import sys
from types import SimpleNamespace

import cv2
import numpy as np

DET_MODEL = 'yolox_tiny_8xb8-300e_humanart-6f3252f9.onnx'
POSE_MODEL = 'rtmw-dw-l-m_simcc-cocktail14_270e-256x192_20231122.onnx'

LEFT_HAND, RIGHT_HAND = 91, 112      # first keypoint of each hand (MediaPipe hand order)
FACE = 23                            # first of the 68 face keypoints
# MediaPipe Pose id -> COCO-WholeBody id (body, eyes, ears, mouth corners, feet); the hands
# below. Every one of the 33 is filled: the landmark filter scales its speed by their box.
MP_FROM_COCO = {
    0: 0, 1: 1, 2: 1, 3: 1, 4: 2, 5: 2, 6: 2, 7: 3, 8: 4,
    9: FACE + 48, 10: FACE + 54,
    11: 5, 12: 6, 13: 7, 14: 8,
    23: 11, 24: 12, 25: 13, 26: 14, 27: 15, 28: 16,
    29: 19, 30: 22, 31: 17, 32: 20,
}
BODY_WRIST = {15: 9, 16: 10}
HAND_OF = {15: LEFT_HAND, 16: RIGHT_HAND, 17: LEFT_HAND, 18: RIGHT_HAND,
           19: LEFT_HAND, 20: RIGHT_HAND, 21: LEFT_HAND, 22: RIGHT_HAND}
HAND_POINTS = {'index_tip': 8, 'index_mcp': 5}
# 17/18 pinky and 21/22 thumb on the knuckles as in MediaPipe Pose (pinky MCP, thumb MCP)
HAND_FIXED = {17: 17, 18: 17, 21: 2, 22: 2}


def import_runtime(env_dir):
    """onnxruntime (GPU build) and rtmlib from env_dir/site-packages, CUDA libraries loaded."""
    site = os.path.join(env_dir, 'site-packages')
    if not os.path.isdir(site):
        raise RuntimeError(f'{site} missing: rebuild the image (Dockerfile, RTMW layer)')
    loaded = sys.modules.get('onnxruntime')
    if loaded is not None and not str(getattr(loaded, '__file__', '')).startswith(site):
        raise RuntimeError(f'onnxruntime already imported from {loaded.__file__}, not {site}')
    if site not in sys.path:
        sys.path.insert(0, site)
    import onnxruntime as ort
    ort.preload_dlls()
    if 'CUDAExecutionProvider' not in ort.get_available_providers():
        raise RuntimeError(f'onnxruntime {ort.__version__} has no CUDA provider')
    from rtmlib import RTMPose, YOLOX
    from rtmlib.tools.solution.pose_tracker import pose_to_bbox
    return ort, RTMPose, YOLOX, pose_to_bbox


def human_score(scores):
    """Mean face score and best hand score, averaged: the robot seen as a person stays low."""
    s = np.clip(scores, 0.0, 1.0)
    hands = max(s[LEFT_HAND:LEFT_HAND + 21].mean(), s[RIGHT_HAND:RIGHT_HAND + 21].mean())
    return 0.5 * (s[FACE:FACE + 68].mean() + hands)


def torso_centre(keypoints, scores):
    """Mean of the confident shoulders and hips, else of the confident body keypoints (px)."""
    for ids in ((5, 6, 11, 12), tuple(range(17))):
        ok = [i for i in ids if scores[i] > 0.3]
        if ok:
            return keypoints[ok].mean(0)
    return keypoints[:17].mean(0)


def to_mediapipe(keypoints, scores, width, height, hand_point='index_tip', wrist='hand',
                 score_low=0.4, score_high=0.9):
    """(33, 3) MediaPipe Pose landmarks (x, y normalised, visibility) of one RTMW person."""
    vis = np.clip((np.asarray(scores, float) - score_low) / max(score_high - score_low, 1e-6), 0.0, 1.0)
    out = np.zeros((33, 3))
    for mp_id, coco in MP_FROM_COCO.items():
        out[mp_id] = (*keypoints[coco], vis[coco])
    tip = HAND_POINTS[hand_point]
    for mp_id, hand in HAND_OF.items():
        if mp_id in BODY_WRIST:
            coco = hand if wrist == 'hand' else BODY_WRIST[mp_id]
        elif mp_id in (19, 20):
            coco = hand + tip
        else:
            coco = hand + HAND_FIXED[mp_id]
        out[mp_id] = (*keypoints[coco], vis[coco])
    out[:, 0] /= float(width)
    out[:, 1] /= float(height)
    return out


def choose_person(centres, humans, areas, tracked, rejected, track_px, min_human):
    """Index of the person to follow, or None.

    The tracked one: the nearest to its last centre within track_px. Otherwise the largest of
    those with a human score >= min_human, away (> track_px) from a rejected place.
    """
    centres = np.asarray(centres, float).reshape(-1, 2)
    if not len(centres):
        return None
    if tracked is not None:
        d = np.linalg.norm(centres - tracked, axis=1)
        if d.min() <= track_px:
            return int(d.argmin())
    ok = [i for i in range(len(centres)) if humans[i] >= min_human
          and (rejected is None or np.linalg.norm(centres[i] - rejected) > track_px)]
    return int(max(ok, key=lambda i: areas[i])) if ok else None


def nms_numpy(boxes, scores, iou_threshold, score_threshold, max_boxes):
    """ONNX NonMaxSuppression of one class: indices of the kept boxes, best score first. boxes (K, 4) as two
    corners (either order of the axes: the IoU is the same), scores (K,); kept: score > score_threshold, greedy,
    IoU > iou_threshold with a kept one suppresses, at most max_boxes."""
    order = np.argsort(-scores, kind='stable')
    order = order[scores[order] > score_threshold]
    if not len(order):
        return order
    b = boxes[order]
    lo, hi = np.minimum(b[:, :2], b[:, 2:]), np.maximum(b[:, :2], b[:, 2:])
    area = np.prod(hi - lo, axis=1)
    keep, alive = [], np.ones(len(order), bool)
    for i in range(len(order)):
        if not alive[i]:
            continue
        keep.append(i)
        if len(keep) == max_boxes:
            break
        inter = np.prod(np.clip(np.minimum(hi[i], hi[i + 1:]) - np.maximum(lo[i], lo[i + 1:]), 0.0, None), axis=1)
        iou = inter / np.maximum(area[i] + area[i + 1:] - inter, 1e-12)
        alive[i + 1:] &= iou <= iou_threshold
    return order[keep]


class HostNmsSession:
    """An onnxruntime session of the person detector with its NonMaxSuppression on the host (7/12/2026).

    On CUDA (RTX 5080 Laptop, onnxruntime-gpu 1.23.2) the NonMaxSuppression node of YOLOX's graph takes ~142 ms
    (80 classes x 3549 boxes), the network ~10 ms. This runs the graph up to the NMS inputs (boxes (1, K, 4), scores (1, C, K))
    on the session's providers and the NMS (nms_numpy, the node's own thresholds) in numpy, and returns the
    graph's outputs: dets (1, n, 5) = box and score, best first, and labels (1, n): the same as the full model.
    The cut model is written once next to the original (<name>_host_nms.onnx; needs the onnx package then).
    """

    # rtmlib keeps only the dets scoring > 0.3 (YOLOX.postprocess): boxes below it are left out of the NMS too.
    # The result is the same (the NMS goes best first: a box below 0.3 never suppresses one above), the greedy
    # loop meets a handful of boxes
    MIN_SCORE = 0.3

    def __init__(self, ort, model_path, sess_options, providers):
        cut_path, params = self._cut(model_path)
        self.iou, self.score_thr, self.max_boxes = params
        self.score_thr = max(self.score_thr, self.MIN_SCORE)
        self.session = ort.InferenceSession(cut_path, sess_options=sess_options, providers=providers)
        self._outputs = [o.name for o in self.session.get_outputs()]
        self._names = [SimpleNamespace(name='dets'), SimpleNamespace(name='labels')]

    @staticmethod
    def _cut(model_path):
        """(path of the model cut at the NMS inputs, (iou, score threshold, max boxes per class))."""
        cut_path = model_path[:-5] + '_host_nms.onnx'
        params_path = cut_path + '.params.npy'
        if not (os.path.exists(cut_path) and os.path.exists(params_path)):
            import onnx
            from onnx import numpy_helper
            model = onnx.load(model_path)
            graph = model.graph
            (nms,) = [n for n in graph.node if n.op_type == 'NonMaxSuppression']
            values = {i.name: numpy_helper.to_array(i) for i in graph.initializer}
            for n in graph.node:
                if n.op_type == 'Constant':
                    values[n.output[0]] = numpy_helper.to_array(n.attribute[0].t)
            max_boxes, iou, score = (float(np.ravel(values[name])[0]) for name in nms.input[2:5])
            onnx.utils.extract_model(model_path, cut_path, [graph.input[0].name], list(nms.input[:2]))
            np.save(params_path, np.array([iou, score, max_boxes]))
        iou, score, max_boxes = np.load(params_path)
        return cut_path, (float(iou), float(score), int(max_boxes))

    def get_inputs(self):
        return self.session.get_inputs()

    def get_outputs(self):
        return self._names

    def get_providers(self):
        return self.session.get_providers()

    def run(self, output_names, feed):
        boxes, scores = self.session.run(self._outputs, feed)
        boxes, scores = boxes[0], scores[0]                 # (K, 4), (C, K)
        rows = []
        # Per class as the node (YOLOX here has COCO's 80 classes over 3549 boxes), only on the boxes above the
        # threshold: a handful
        classes, index = np.nonzero(scores > self.score_thr)
        for c in np.unique(classes):
            sel = index[classes == c]
            for k in sel[nms_numpy(boxes[sel], scores[c, sel], self.iou, self.score_thr, self.max_boxes)]:
                rows.append((*boxes[k], scores[c, k], c))
        rows.sort(key=lambda r: -r[4])
        out = np.array(rows, dtype=np.float32).reshape(-1, 6)
        return [out[None, :, :5], out[None, :, 5].astype(np.int64)]


class RtmwPose:
    """RTMW on the GPU with MediaPipe Pose's process / reset / close (see the module doc)."""

    def __init__(self, env_dir, det_every=10, min_human=0.5, max_people=3, track_frac=0.15,
                 reject_frames=0, hand_point='index_tip', wrist='hand', score_low=0.4,
                 score_high=0.9, tensorrt=False, cpu_threads=2, det_device='cuda', det_threads=4):
        if hand_point not in HAND_POINTS:
            raise ValueError(f'hand_point must be one of {tuple(HAND_POINTS)}')
        if wrist not in ('hand', 'body'):
            raise ValueError("wrist must be 'hand' or 'body'")
        if det_device not in ('cpu', 'cuda', 'cuda_full'):
            raise ValueError("det_device must be 'cuda', 'cpu' or 'cuda_full'")
        ort, RTMPose, YOLOX, self._pose_to_bbox = import_runtime(env_dir)
        models = os.path.join(env_dir, 'checkpoints')
        self.det = YOLOX(os.path.join(models, DET_MODEL), model_input_size=(416, 416),
                         backend='onnxruntime', device='cuda')
        self.pose = RTMPose(os.path.join(models, POSE_MODEL), model_input_size=(192, 256),
                            backend='onnxruntime', device='cuda')
        # Own sessions: few CPU threads for what falls back to the CPU (the controllers need the
        # cores), TensorRT FP16 optional (first start builds its engines, ~2 min, cached)
        options = ort.SessionOptions()
        options.intra_op_num_threads = int(cpu_threads)
        options.inter_op_num_threads = 1
        providers = [('CUDAExecutionProvider', {'device_id': 0}), 'CPUExecutionProvider']
        if tensorrt:
            cache = os.path.join(env_dir, 'trt_cache')
            os.makedirs(cache, exist_ok=True)
            providers.insert(0, ('TensorrtExecutionProvider', {
                'trt_fp16_enable': True, 'trt_engine_cache_enable': True,
                'trt_engine_cache_path': cache, 'trt_timing_cache_enable': True}))
        self.pose.session = ort.InferenceSession(self.pose.onnx_model, sess_options=options, providers=providers)
        # The person detector (7/12/2026, RTX 5080 Laptop, onnxruntime-gpu 1.23.2): the NonMaxSuppression node
        # inside YOLOX's graph takes 142 ms on CUDA (the network < 2 ms), so every det_every-th frame took ~150 ms
        # (the same in kuka-thales' image). cuda (default): the network on CUDA, the NMS in numpy (HostNmsSession);
        # cpu: the whole model on the CPU (17.5 / 33 ms with 8 / 2 threads); cuda_full: as rtmlib, NMS on CUDA
        if det_device == 'cuda':
            self.det.session = HostNmsSession(ort, self.det.onnx_model, options, providers)
        elif det_device == 'cpu':
            det_options = ort.SessionOptions()
            det_options.intra_op_num_threads = int(det_threads)
            det_options.inter_op_num_threads = 1
            self.det.session = ort.InferenceSession(self.det.onnx_model, sess_options=det_options,
                                                    providers=['CPUExecutionProvider'])
        else:
            self.det.session = ort.InferenceSession(self.det.onnx_model, sess_options=options, providers=providers)
        self.provider = self.pose.session.get_providers()[0]
        self.det_every = max(1, int(det_every))
        self.min_human = float(min_human)
        self.max_people = max(1, int(max_people))
        self.track_frac = float(track_frac)
        self.reject_frames = int(reject_frames)
        self.hand_point, self.wrist = hand_point, wrist
        self.score_low, self.score_high = float(score_low), float(score_high)
        self.reset_state()
        # First CUDA runs pick their kernels (~1 s): here, not on the first frame of a person
        blank = np.zeros((480, 848, 3), np.uint8)
        for _ in range(3):
            self.det(blank)
            self.pose(blank, bboxes=[[200, 40, 520, 470]])
        self.reset_state()

    def reset_state(self):
        self.frame = 0
        self.boxes = []
        self.tracked = None
        self.rejected, self.rejected_until = None, -1

    def reset(self):
        """Look for the person again: the tracked one is not a person (PoseRedetector)."""
        if self.tracked is not None:
            self.rejected, self.rejected_until = self.tracked.copy(), self.frame + self.reject_frames
        self.tracked = None
        self.boxes = []

    def close(self):
        self.det = self.pose = None

    def process(self, rgb):
        """MediaPipe-like result of one RGB frame."""
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)   # rtmlib's models take OpenCV's BGR
        height, width = rgb.shape[:2]
        if self.frame % self.det_every == 0 or not self.boxes:
            self.boxes = list(self.det(bgr))
        self.frame += 1
        if self.frame > self.rejected_until:
            self.rejected = None
        result = SimpleNamespace(pose_landmarks=None)
        if not len(self.boxes):
            self.tracked = None
            return result
        # Largest boxes first, at most max_people (each costs one pose inference)
        boxes = sorted(self.boxes, key=lambda b: -(b[2] - b[0]) * (b[3] - b[1]))[:self.max_people]
        keypoints, scores = self.pose(bgr, bboxes=boxes)
        self.boxes = [self._pose_to_bbox(k) for k in keypoints]
        centres = [torso_centre(k, s) for k, s in zip(keypoints, scores)]
        humans = [human_score(s) for s in scores]
        areas = [np.ptp(k[:17, 0]) * np.ptp(k[:17, 1]) for k in keypoints]
        i = choose_person(centres, humans, areas, self.tracked, self.rejected,
                          self.track_frac * width, self.min_human)
        if i is None:
            self.tracked = None
            return result
        self.tracked = np.asarray(centres[i], float)
        lm = to_mediapipe(keypoints[i], scores[i], width, height, self.hand_point, self.wrist,
                          self.score_low, self.score_high)
        result.pose_landmarks = landmark_list(lm)
        # The whole body for the arm forecast (6/12/2026): COCO 0-16 pixels and RTMW scores
        result.body = (np.asarray(keypoints[i][:17], float), np.asarray(scores[i][:17], float))
        return result


def landmark_list(lm):
    """MediaPipe NormalizedLandmarkList from (33, 3) x, y, visibility."""
    from mediapipe.framework.formats import landmark_pb2
    out = landmark_pb2.NormalizedLandmarkList()
    for x, y, v in lm:
        out.landmark.add(x=float(x), y=float(y), z=0.0, visibility=float(v))
    return out
