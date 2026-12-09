"""Pinocchio / URDF helpers and joint-state management.

``JointStateManager`` (merged from ``joint_state.py``) lives here so that
all Pinocchio-dependent code is in a single module.
"""

from __future__ import annotations

import os
import tempfile
from typing import List

import numpy as np


from . import robot_description
from .constants import JOINT_NAMES
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from franka_thales_experiments.utils.math_utils import rpy_to_matrix

try:
    import pinocchio as pin
except ImportError as exc:
    raise ImportError(
        'pinocchio is required but not installed. '
        'Install with: pip install pin'
    ) from exc


# ---------------------------------------------------------------------------
# URDF generation
# ---------------------------------------------------------------------------

def generate_urdf_from_xacro() -> str:
    """URDF string of the FR3 with its TCP frame (utils.robot_description)."""
    return robot_description.urdf_xml()


# ---------------------------------------------------------------------------
# Model loading
# ---------------------------------------------------------------------------

def load_pinocchio_model(urdf_xml: str):
    """Build a Pinocchio model + data from a URDF XML string.

    Returns ``(model, data)`` tuple.
    """
    with tempfile.NamedTemporaryFile(
        mode='w', suffix='.urdf', delete=False
    ) as tmp:
        tmp.write(urdf_xml)
        tmp_path = tmp.name
    try:
        model = pin.buildModelFromUrdf(tmp_path)
    finally:
        os.unlink(tmp_path)
    data = model.createData()
    return model, data


# ---------------------------------------------------------------------------
# Frame / joint resolution
# ---------------------------------------------------------------------------


def resolve_arm_joint_ids(model) -> List[int]:
    """Return Pinocchio joint IDs for the arm joints (JOINT_NAMES order).

    Raises ``RuntimeError`` if any joint is missing.
    """
    ids: List[int] = []
    for jname in JOINT_NAMES:
        if not model.existJointName(jname):
            raise RuntimeError(f'Joint "{jname}" not in Pinocchio model')
        ids.append(model.getJointId(jname))
    return ids


# ---------------------------------------------------------------------------
# Forward kinematics & Jacobian
# ---------------------------------------------------------------------------


# ---------------------------------------------------------------------------
# SO(3) logarithm (axis*angle) — robust orientation error
# ---------------------------------------------------------------------------

def so3_log(R_err: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    """SO(3) logarithm: axis * angle of R_err, in the frame R_err is written in. Exact for any angle (the norm is the
    geodesic angle, monotone on [0, pi]); 1/2 vee(R - R^T) near 0, the axis from R + I near pi."""
    cos_t = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_t)
    vee = np.array([R_err[2, 1] - R_err[1, 2],
                    R_err[0, 2] - R_err[2, 0],
                    R_err[1, 0] - R_err[0, 1]])
    if angle < eps:
        return 0.5 * vee
    if (np.pi - angle) < eps:
        A = (R_err + np.eye(3)) / 2.0          # = a·aᵀ  (a = unit axis)
        k = int(np.argmax(np.diag(A)))
        axis = A[:, k] / np.sqrt(max(A[k, k], 0.0))
        axis = axis / np.linalg.norm(axis)
        if np.dot(axis, vee) < 0.0:            # keep continuity with the else-branch
            axis = -axis
        return angle * axis
    axis = vee / (2.0 * np.sin(angle))
    return angle * axis


# ---------------------------------------------------------------------------
# Damped-least-squares solver
# ---------------------------------------------------------------------------


# ---------------------------------------------------------------------------
# Joint-state subscription manager (merged from joint_state.py)
# ---------------------------------------------------------------------------


# ---- Cartesian helpers of the main branch (cartesian_commander, ros_utils) ----
"""Forward kinematics and Jacobian of a serial chain read from the URDF.

numpy only, no ROS dependency: usable in the analysis scripts and the tests too.
The chain goes from base_link to tip_link along the URDF joints; the fixed joints are
folded into the transforms, the revolute/continuous/prismatic ones are the variables q
(in the order they are met along the chain).
"""


MOVABLE_TYPES = ("revolute", "continuous", "prismatic")


def axis_angle_matrix(axis, angle):
    """Rotation by angle about the unit axis (Rodrigues' formula)."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ]
    )


def transform(rotation=None, translation=None):
    T = np.eye(4)
    if rotation is not None:
        T[:3, :3] = rotation
    if translation is not None:
        T[:3, 3] = translation
    return T


def matrix_to_quaternion(R):
    """Quaternion (x, y, z, w) from a rotation matrix."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quaternion_to_matrix(q):
    """Rotation matrix from a quaternion (x, y, z, w)."""
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def orientation_error(R_desired, R_current):
    """Orientation error as an axis*angle vector (base frame), from R_current to R_desired."""
    R_err = R_desired @ R_current.T
    cos_angle = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    if angle < 1e-9:
        return np.zeros(3)
    v = np.array([R_err[2, 1] - R_err[1, 2], R_err[0, 2] - R_err[2, 0], R_err[1, 0] - R_err[0, 1]])
    if np.pi - angle < 1e-6:
        # Near 180 deg: the axis from the dominant column of (R + I)
        M = (R_err + np.eye(3)) / 2.0
        axis = M[:, np.argmax(np.diag(M))]
        return angle * axis / np.linalg.norm(axis)
    return angle * v / (2.0 * np.sin(angle))


@dataclass
class Segment:
    """A joint of the chain: the fixed transform from the parent, then the joint's motion."""

    joint_name: str
    joint_type: str
    origin: np.ndarray
    axis: np.ndarray
    child_link: str
    index: int  # index in q, -1 for the fixed joints


class KinematicChain:
    def __init__(self, segments, base_link, limits):
        self.segments = segments
        self.base_link = base_link
        self.joint_names = [s.joint_name for s in segments if s.index >= 0]
        self.links = [base_link] + [s.child_link for s in segments]
        self.lower = np.array([limits[n][0] for n in self.joint_names])
        self.upper = np.array([limits[n][1] for n in self.joint_names])
        self.max_velocity = np.array([limits[n][2] for n in self.joint_names])
        # For each link, how many moving joints come before it (the useful Jacobian columns)
        self._movable_before = {base_link: 0}
        count = 0
        for s in segments:
            if s.index >= 0:
                count += 1
            self._movable_before[s.child_link] = count

    @property
    def n_joints(self):
        return len(self.joint_names)

    @classmethod
    def from_urdf(cls, urdf, base_link="base_link", tip_link="tool0"):
        """Builds the chain from a URDF string (or the path of a .urdf file)."""
        if not urdf.lstrip().startswith("<"):
            with open(urdf, encoding="utf-8") as f:
                urdf = f.read()
        root = ET.fromstring(urdf)
        by_child = {}
        for joint in root.findall("joint"):
            by_child[joint.find("child").attrib["link"]] = joint

        # Si risale da tip_link a base_link
        chain = []
        link = tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f"'{tip_link}' non discende da '{base_link}' nell'URDF")
            joint = by_child[link]
            chain.append(joint)
            link = joint.find("parent").attrib["link"]
        chain.reverse()

        segments = []
        limits = {}
        index = 0
        for joint in chain:
            jtype = joint.attrib["type"]
            name = joint.attrib["name"]
            origin = joint.find("origin")
            xyz = [0.0, 0.0, 0.0]
            rpy = [0.0, 0.0, 0.0]
            if origin is not None:
                xyz = [float(v) for v in origin.attrib.get("xyz", "0 0 0").split()]
                rpy = [float(v) for v in origin.attrib.get("rpy", "0 0 0").split()]
            axis_el = joint.find("axis")
            axis = np.array([1.0, 0.0, 0.0])
            if axis_el is not None:
                axis = np.array([float(v) for v in axis_el.attrib["xyz"].split()])
                axis = axis / np.linalg.norm(axis)
            movable = jtype in MOVABLE_TYPES
            segments.append(
                Segment(
                    joint_name=name,
                    joint_type=jtype,
                    origin=transform(rpy_to_matrix(*rpy), xyz),
                    axis=axis,
                    child_link=joint.find("child").attrib["link"],
                    index=index if movable else -1,
                )
            )
            if movable:
                limit = joint.find("limit")
                lower, upper, velocity = -np.inf, np.inf, np.inf
                if limit is not None and jtype != "continuous":
                    lower = float(limit.attrib.get("lower", -np.inf))
                    upper = float(limit.attrib.get("upper", np.inf))
                if limit is not None and "velocity" in limit.attrib:
                    velocity = float(limit.attrib["velocity"])
                limits[name] = (lower, upper, velocity)
                index += 1
        out = cls(segments, base_link, limits)
        out._urdf, out._tip = urdf, tip_link
        return out

    # forward() and jacobian() of the tip through pinocchio (~2 us instead of ~180 us) when it imports and agrees with the
    # Python walk at the first call; everything else through the walk. FRANKA_KIN_BACKEND=chain: the walk only.
    _pin = None

    def _pin_ready(self):
        if self._pin is None:
            self._pin = False
            if os.environ.get('FRANKA_KIN_BACKEND', 'pinocchio') != 'chain' and getattr(self, '_urdf', None):
                try:
                    self._pin = self._build_pin()
                except Exception:  # noqa: BLE001 - no pinocchio, a model it cannot read, or a mismatch: the walk
                    self._pin = False
        return self._pin

    def _build_pin(self):
        import threading
        import pinocchio as pin
        m = pin.buildModelFromXML(self._urdf)
        idx = []
        for n in self.joint_names:
            j = m.joints[m.getJointId(n)]
            if j.nq != 1:
                return False
            idx.append(j.idx_q)
        fid, bid = m.getFrameId(self._tip), m.getFrameId(self.base_link)
        if fid >= len(m.frames) or bid >= len(m.frames):
            return False
        local = threading.local()   # one pinocchio Data per thread (the follower's IK runs in its own thread)

        def data():
            d = getattr(local, 'd', None)
            if d is None:
                d = local.d = m.createData()
            return d
        P = dict(pin=pin, m=m, data=data, idx=np.array(idx), fid=fid, bid=bid, q0=pin.neutral(m))
        self._pin = P
        rng = np.random.default_rng(0)
        lo = np.where(np.isfinite(self.lower), self.lower, -np.pi)
        hi = np.where(np.isfinite(self.upper), self.upper, np.pi)
        for _ in range(8):
            q = rng.uniform(lo, hi)
            fr, ax, org = self._walk(q)
            Jw = self._jacobian_walk(q, None, None, (fr, ax, org))
            if (np.abs(self._pin_forward(q) - fr[self.links[-1]]).max() > 1e-9
                    or np.abs(self._pin_jacobian(q) - Jw).max() > 1e-9):
                return False
        return P

    def _pin_q(self, q):
        P = self._pin
        x = P['q0'].copy()
        x[P['idx']] = q
        return P, x

    def _pin_forward(self, q):
        P, x = self._pin_q(q)
        d = P['data']()
        P['pin'].framesForwardKinematics(P['m'], d, x)
        Tb = d.oMf[P['bid']].homogeneous
        Tt = d.oMf[P['fid']].homogeneous
        return np.linalg.solve(Tb, Tt) if P['bid'] else Tt

    def _pin_jacobian(self, q):
        P, x = self._pin_q(q)
        d = P['data']()
        pin = P['pin']
        J = pin.computeFrameJacobian(P['m'], d, x, P['fid'], pin.LOCAL_WORLD_ALIGNED)[:, P['idx']]
        if P['bid']:   # expressed in the base link's axes (a fixed base: no movable joint above it in this chain)
            Rb = d.oMf[P['bid']].rotation
            J = np.vstack([Rb.T @ J[:3], Rb.T @ J[3:]])
        return J

    def _walk(self, q):
        """Transforms of all the links and axes/origins of the moving joints in the base frame."""
        q = np.asarray(q, dtype=float)
        if q.shape != (self.n_joints,):
            raise ValueError(f"q must have {self.n_joints} values, not {q.shape}")
        frames = {self.base_link: np.eye(4)}
        axes = np.zeros((self.n_joints, 3))
        origins = np.zeros((self.n_joints, 3))
        T = np.eye(4)
        for s in self.segments:
            T = T @ s.origin
            if s.index >= 0:
                axes[s.index] = T[:3, :3] @ s.axis
                origins[s.index] = T[:3, 3]
                if s.joint_type == "prismatic":
                    T = T @ transform(translation=s.axis * q[s.index])
                else:
                    T = T @ transform(axis_angle_matrix(s.axis, q[s.index]))
            frames[s.child_link] = T.copy()
        return frames, axes, origins

    def forward(self, q, link=None):
        """4x4 pose of link (by default the last of the chain) in the base frame."""
        if (link is None or link == self.links[-1]) and self._pin_ready():
            q = np.asarray(q, dtype=float)
            if q.shape != (self.n_joints,):
                raise ValueError(f"q must have {self.n_joints} values, not {q.shape}")
            return self._pin_forward(q)
        frames, _, _ = self._walk(q)
        return frames[link or self.links[-1]]


    def jacobian(self, q, link=None, point=None, frames_axes_origins=None):
        """Geometric 6xN Jacobian (rows 0-2 linear, 3-5 angular) of a point fixed to link.

        point is in the link's frame (default: the link origin). The result of _walk can be passed
        so it is not computed again when many points with the same q are needed.
        """
        if (link is None or link == self.links[-1]) and point is None and frames_axes_origins is None and self._pin_ready():
            q = np.asarray(q, dtype=float)
            if q.shape != (self.n_joints,):
                raise ValueError(f"q must have {self.n_joints} values, not {q.shape}")
            return self._pin_jacobian(q)
        return self._jacobian_walk(q, link, point, frames_axes_origins)

    def _jacobian_walk(self, q, link=None, point=None, frames_axes_origins=None):
        link = link or self.links[-1]
        frames, axes, origins = frames_axes_origins or self._walk(q)
        T = frames[link]
        p = T[:3, 3] if point is None else T[:3, :3] @ np.asarray(point, dtype=float) + T[:3, 3]
        J = np.zeros((6, self.n_joints))
        types = {s.index: s.joint_type for s in self.segments if s.index >= 0}
        for i in range(self._movable_before[link]):
            if types[i] == "prismatic":
                J[:3, i] = axes[i]
            else:
                J[:3, i] = np.cross(axes[i], p - origins[i])
                J[3:, i] = axes[i]
        return J

    def point_jacobians(self, q, points):
        """Positions (Mx3) and linear Jacobians (Mx3xN) of points [(link, xyz_in_link), ...]."""
        cache = self._walk(q)
        frames = cache[0]
        positions = np.zeros((len(points), 3))
        jacobians = np.zeros((len(points), 3, self.n_joints))
        for k, (link, xyz) in enumerate(points):
            T = frames[link]
            positions[k] = T[:3, :3] @ np.asarray(xyz, dtype=float) + T[:3, 3]
            jacobians[k] = self.jacobian(q, link, xyz, cache)[:3]
        return positions, jacobians


def damped_pseudoinverse(J, damping=0.05, threshold=0.05):
    """Damped least-squares pseudoinverse, the damping growing near the singularities
    (smallest singular value under threshold)."""
    sigma_min = np.linalg.svd(J, compute_uv=False)[-1]
    lam2 = 0.0
    if sigma_min < threshold:
        lam2 = (1.0 - (sigma_min / threshold) ** 2) * damping**2
    JJt = J @ J.T
    return J.T @ np.linalg.inv(JJt + lam2 * np.eye(JJt.shape[0]))
