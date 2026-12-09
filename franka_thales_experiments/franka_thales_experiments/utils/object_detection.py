"""Object held by a hand in a camera image: the object's measure and the gates shared with the YOLO detector (utils/yolo_hands.py). Used by nodes/object_in_hand.py; no ROS node here.

NEAR_HAND_PX is rescaled by the node for the D405 resolution at run time: read it as object_detection.NEAR_HAND_PX."""
import os

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

# perception models: under /ros2_ws in the Franka container; on the KUKA set HANDOVER_MODELS_ROOT
MODELS_ROOT = os.environ.get('HANDOVER_MODELS_ROOT', '/ros2_ws')
# the light hand-object network (YOLO11s-seg run11_ep1, 61 MB, not in git)
YOLO_WEIGHTS = os.environ.get('HANDOVER_YOLO_WEIGHTS', f'{MODELS_ROOT}/hand_object_yolo/base2_ep10.pt')   # 19/11: the new base (lab_data/yolo_ft, obiettivi_2026-11-19.md); run11_ep1.pt stays next to it

CROP_M = 0.30          # half side of the palm-centred crop [m]
DEPTH_BAND_M = 0.15    # object pixels must be this close to the palm depth
MIN_IN_BAND = 0.2      # ... at least this fraction (thin objects: rest is background)
MAX_OBJ_HAND = 2.5     # object box / hand box size (rejects table, robot)
JUMP_M = 0.20          # palm jump meaning "another hand": forget the object
MAX_CENTROID_M = 0.20  # visible object surface farther than this from the palm: background
MAX_LATERAL_M = 0.12   # centroid this far to the side of the hand (half hand + object radius): not in it
THIN_RATIO = 2.5       # mask principal axes ratio above which an object is thin and elongated
NEAR_HAND_PX = 200     # D405: hand box nearest the projected palm (calibrations put it ~120 px off)
# The D405 pixel constants are for 640x480; other resolutions scale them by the focal length.
D405_FX_640 = 389.2    # D405 colour fx at 640x480 (480x270: 242.6)
NEAR_HAND_PX_640 = NEAR_HAND_PX
SWITCH_FRAMES = 3      # frames in a row the palm must be in / out of the D405 image to switch camera
ARM_LINKS = tuple(f'fr3_link{i}' for i in range(1, 9))  # FR3 arm capsules between these origins: not the gripper (the hand)
                       # Arm capsule radius 5 cm + 5 cm of calibration and depth error.
ARM_R = 0.10           # arm radius 5 cm (fr3_complete.yaml) + 5 cm of calibration and depth error
ON_ARM = 0.5           # object rejected with more than this fraction of its pixels on the arm
TF_WAIT_S = 0.05       # 19/11: wait for the robot TF at the image time at most this (the arm's /tf now at 250 Hz: ~never waits)
TF_AHEAD_MAX_S = 0.1   # ... and only for an image at most this much newer than the last TF (else: the latest TF at once)


def elongated(mask):
    """Thin elongated mask (pen, screwdriver): main axis > THIN_RATIO x the other."""
    v, u = np.nonzero(mask)
    if len(u) < 5:
        return False
    p = np.column_stack([u, v]).astype(float)
    s = np.linalg.svd(p - p.mean(0), full_matrices=False)[1]
    return s[0] > THIN_RATIO * s[1]


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def raw_image_view(raw):
    """(height, width, step, data offset) of a serialized sensor_msgs/Image (little-endian CDR after its 4-byte encapsulation): its
    pixels read in place, without deserializing the message (18/11)."""
    import struct
    o = 12                                                  # encapsulation, header.stamp
    o += 4 + struct.unpack_from('<I', raw, o)[0]            # header.frame_id
    o = 4 + ((o - 4 + 3) & ~3)
    h, w = struct.unpack_from('<II', raw, o)
    o += 8
    o += 4 + struct.unpack_from('<I', raw, o)[0] + 1        # encoding, is_bigendian
    o = 4 + ((o - 4 + 3) & ~3)
    step = struct.unpack_from('<I', raw, o)[0]
    return h, w, step, o + 8                                # step, data length


class RawImage:
    """An image as it arrived (serialized), with its stamp read from the CDR header (13/11/2026, the D405 at 30 Hz: the node received
    only 108-139 frames in 5 s, 22-28 Hz, because every colour and depth frame was deserialized in the subscription callback, ~1.5 MB per
    frame pair, in the process that also runs the network; now only the frame the worker takes is deserialized, once)."""
    __slots__ = ('raw', 'header', '_msg')

    def __init__(self, raw):
        import struct
        from types import SimpleNamespace
        sec, nsec = struct.unpack_from('<iI', raw, 4)  # 4 bytes of CDR encapsulation, then std_msgs/Header.stamp
        self.raw, self.header, self._msg = raw, SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec)), None

    def msg(self):
        if self._msg is None:
            self._msg = deserialize_message(self.raw, Image)
        return self._msg



def observation_fresh(t_state, t_observed, hold_s):
    """The last D405/D455 detection belongs to the hand state at t_state. 12/11 lab demo: the detection can be NEWER than the state (hand
    tracker 117 ms late, YOLO 63 ms): 0 <= t_state - t_observed threw away 99 % of those states. Either order, within hold_s."""
    return t_observed is not None and abs(t_state - t_observed) <= hold_s

def outline_px(o, shift, multi):
    """HandObjectState outline: the largest piece, or (multi) every piece separated by (-1, -1)
    (grasp_pose_hggd.outline_polys reads both)."""
    if not multi or len(o.get('pieces', [])) < 2:
        return np.round(o['contour'] + shift).astype(int).ravel().tolist()
    flat = []
    for k, piece in enumerate(o['pieces']):
        flat += ([-1, -1] if k else []) + np.round(piece + shift).astype(int).ravel().tolist()
    return flat


def measure(obj, depth, K, palm_z, thin_objects=True, preserve_holes=False):
    """Outline, box, centroid (camera) and principal extents of the object.

    3D only from object pixels near the palm depth: the mask of a thin object
    (pen) or one bleeding onto the background has mostly background depth.
    """
    m = obj['mask'].astype(np.uint8)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contour = cv2.approxPolyDP(max(cs, key=cv2.contourArea), 1.5, True).reshape(-1, 2)
    # Every piece of the object over 15 % of the largest (the fingers can split it).
    big = max(cv2.contourArea(c) for c in cs)
    pieces = [cv2.approxPolyDP(c, 1.5, True).reshape(-1, 2).astype(float) for c in cs if cv2.contourArea(c) >= 0.15 * big]
    if preserve_holes:
        from franka_thales_experiments.utils.grasp_masks import contours_with_holes
        pieces = contours_with_holes(m)
    x, y, bw, bh = cv2.boundingRect(m)
    out = {'contour': contour.astype(float), 'pieces': pieces, 'bbox': np.array([x, y, x + bw, y + bh], float),
           'centroid': None, 'dims': np.full(3, np.nan), 'score': obj['score']}
    # depth of the object only: drop the fingers wrapped around it
    hand = cv2.dilate(obj['hand'].astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    thin = thin_objects and elongated(obj['mask'])
    mask = obj['mask']
    if thin:
        # Only the mask pieces attached to the hand (a separate piece is background).
        near_hand = cv2.dilate(obj['hand'].astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
        n, labels = cv2.connectedComponents(mask.astype(np.uint8))
        attached = np.isin(labels, [c for c in range(1, n) if (near_hand & (labels == c)).any()])
        if attached.sum() >= 30:
            mask = attached
    for m in (mask & ~hand, mask):  # whole mask if fingers cover it
        v, u = np.nonzero(m)
        z = depth[v, u]
        keep = (z > 0.1) & (np.abs(z - palm_z) < DEPTH_BAND_M)
        if thin and keep.sum() < 30:
            continue
        if thin:
            # Thin-object pixels at the depth of the object near the fingers, so its length is complete.
            z = np.where(keep, z, np.median(z[keep]))
            keep = np.ones_like(keep)
            break
        if keep.sum() >= 30:
            break
    else:
        if not thin:
            return out
        v, u = np.nonzero(mask & ~hand)
        if len(u) < 30:
            return out
        z = np.full(len(u), palm_z)
        keep = np.ones(len(u), bool)
    u, v, z = u[keep], v[keep], z[keep]
    keep = np.abs(z - np.median(z)) < 0.10  # background bleeding at the outline
    fx, fy, cx, cy = K
    p = np.column_stack([(u - cx) * z / fx, (v - cy) * z / fy, z])[keep]
    c = p.mean(0)
    _, _, axes = np.linalg.svd(p - c, full_matrices=False)
    q = (p - c) @ axes.T
    out['centroid'] = c
    out['dims'] = np.sort(np.percentile(q, 98, 0) - np.percentile(q, 2, 0))[::-1]
    return out

