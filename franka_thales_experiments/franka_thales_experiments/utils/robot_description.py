"""The robot this package drives: the Franka FR3 with the Franka Hand (1/12/2026: the structure of the KUKA package,
kuka_thales_experiments, mirrored for the FR3).

Everything robot-specific lives here, read from ``config/fr3_complete.yaml`` (``robot:``):

* the URDF the nodes load into Pinocchio: franka_description's xacro (robots/fr3/fr3.urdf.xacro, hand:=true,
  ee_id:=franka_hand) plus, on request, one ``<link>_sc`` frame per self-collision capsule;
* the capsules of the robot (:func:`segment_points`), rigid on one link each;
* the official joint limits (:func:`load_joint_limits`).

Without ``franka_description`` (unit tests on a machine with no ROS workspace) the URDF
falls back to ``urdf/fr3.urdf`` in this package, generated from the same xacro.
Pure numpy + stdlib apart from the optional ament/xacro imports.
"""

from __future__ import annotations

import os
import pathlib
import xml.etree.ElementTree as ET
from functools import lru_cache

import numpy as np
import yaml

PACKAGE = 'franka_thales_experiments'
DESCRIPTION_PACKAGE = 'franka_description'


def package_share() -> str:
    """Share directory of this package, or its source tree when it is not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(PACKAGE)
    except Exception:                                   # noqa: BLE001
        return str(pathlib.Path(__file__).resolve().parents[2])


def config_path(name: str) -> str:
    return os.path.join(package_share(), 'config', name)


@lru_cache(maxsize=None)
def robot_config() -> dict:
    """The ``robot:`` section of fr3_complete.yaml."""
    with open(config_path('fr3_complete.yaml')) as f:
        return yaml.safe_load(f)['robot']


def joint_names() -> list:
    return list(robot_config()['joint_names'])


def base_frame() -> str:
    return str(robot_config()['base_frame'])


def tcp_frame() -> str:
    return str(robot_config()['tcp_frame'])


# ── URDF ─────────────────────────────────────────────────────────────────────

def _robot_urdf_xml(model: str) -> str:
    """franka_description's URDF of ``model`` (fr3) with the Franka Hand, or the copy bundled with this package."""
    try:
        import xacro
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory(DESCRIPTION_PACKAGE)
        path = os.path.join(share, 'robots', model, f'{model}.urdf.xacro')
        return xacro.process_file(path, mappings={'hand': 'true', 'ee_id': 'franka_hand'}).toxml()
    except Exception:                                   # noqa: BLE001
        bundled = os.path.join(package_share(), 'urdf', f'{model}.urdf')
        with open(bundled) as f:
            return f.read()


def _fixed_link(root, name, parent, xyz=(0.0, 0.0, 0.0)):
    link = ET.SubElement(root, 'link', name=name)
    joint = ET.SubElement(root, 'joint', name=f'{parent}-{name}', type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)
    ET.SubElement(joint, 'origin', xyz=' '.join(f'{v:.6g}' for v in xyz), rpy='0 0 0')
    return link


def _add_capsule(link, p0, p1, radius):
    """Cylinder + two spheres, the layout franka_description's collision_capsule uses."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    axis = p1 - p0
    length = float(np.linalg.norm(axis))
    z = axis / length if length > 1e-9 else np.array([0.0, 0.0, 1.0])
    # rpy turning the cylinder's z onto `axis`: pitch then yaw (roll is free)
    pitch = float(np.arctan2(np.hypot(z[0], z[1]), z[2]))
    yaw = float(np.arctan2(z[1], z[0]))
    mid = 0.5 * (p0 + p1)
    coll = ET.SubElement(link, 'collision')
    ET.SubElement(coll, 'origin', xyz=' '.join(f'{v:.6g}' for v in mid),
                  rpy=f'0 {pitch:.9g} {yaw:.9g}')
    geom = ET.SubElement(coll, 'geometry')
    ET.SubElement(geom, 'cylinder', radius=f'{radius:.6g}', length=f'{length:.6g}')
    for end in (p0, p1):
        sph = ET.SubElement(link, 'collision')
        ET.SubElement(sph, 'origin', xyz=' '.join(f'{v:.6g}' for v in end), rpy='0 0 0')
        ET.SubElement(ET.SubElement(sph, 'geometry'), 'sphere', radius=f'{radius:.6g}')


def urdf_xml(with_sc: bool = False, sc_margin: float | None = None) -> str:
    """URDF of the robot with the TCP frame and, with ``with_sc``, the ``*_sc`` capsules.

    ``sc_margin`` [m] is added to every self-collision radius (franka_description's
    ``safety_distance``); None = its 0.03 m default.
    """
    cfg = robot_config()
    root = ET.fromstring(_robot_urdf_xml(cfg['model']))
    # Drop the ros2_control block and the Gazebo tags: model only
    for tag in ('ros2_control', 'gazebo'):
        for el in list(root.findall(tag)):
            root.remove(el)
    if not any(l.get('name') == cfg['tcp_frame'] for l in root.findall('link')):   # fr3_hand_tcp is already in the FR3 URDF
        _fixed_link(root, cfg['tcp_frame'], cfg['tcp_parent'], cfg['tcp_offset'])
    if with_sc:
        # None = franka_description's safety_distance default
        margin = 0.03 if sc_margin is None else float(sc_margin)
        for seg in cfg['segments']:
            if not seg.get('self_collision', False):
                continue
            # One frame per capsule, ``<link>_sc`` as franka_description names them
            # (self_collision.body_chain_index reads the link back from it)
            sc = _fixed_link(root, f"{seg['link']}_sc", seg['link'])
            _add_capsule(sc, seg['p0'], seg['p1'], float(seg['radius']) + margin)
    return ET.tostring(root, encoding='unicode')


# ── Capsules ─────────────────────────────────────────────────────────────────

def segment_points(seg: dict, transforms: dict):
    """World endpoints (p0, p1) of a capsule, or None when its link is not in ``transforms``.

    ``transforms`` maps a link name to (R, t). Two layouts are accepted: the iisy one, both
    ends in the frame of ``seg['link']``; and the FR3 one, ``start_link``/``end_link`` origins.
    """
    if 'link' in seg:
        if seg['link'] not in transforms:
            return None
        R, t = transforms[seg['link']]
        return (t + R @ np.asarray(seg['p0'], float),
                t + R @ np.asarray(seg['p1'], float))
    if seg['start_link'] not in transforms or seg['end_link'] not in transforms:
        return None
    return transforms[seg['start_link']][1], transforms[seg['end_link']][1]


def segment_link(seg: dict) -> str:
    """The link a capsule moves with (its Jacobian frame)."""
    return seg['link'] if 'link' in seg else seg['start_link']


def control_point_alphas(n: int) -> list:
    """Where the n control points of a capsule sit, as fractions of p0 -> p1."""
    if n <= 0:
        return []
    if n == 1:
        return [0.5]
    return [k / (n - 1) for k in range(n)]


def control_points(transforms: dict, robot_cfg: dict | None = None) -> list:
    """The control points of every capsule, in (seg_idx, cp_idx) order.

    Each is a dict with ``point``/``position`` (world), ``seg_idx``, ``cp_idx``, ``radius``,
    ``start_link`` = ``end_link`` = the link it is rigid on (the frame its Jacobian is taken
    in, and the ``robot_link_name`` it is published under), ``name`` and ``source_capsule``.
    """
    cfg = robot_cfg if robot_cfg is not None else robot_config()
    out = []
    for i, seg in enumerate(cfg['segments']):
        n_cp = int(seg.get('control_points', 0))
        if n_cp <= 0:
            continue
        ends = segment_points(seg, transforms)
        if ends is None:
            continue
        p0, p1 = ends
        link = segment_link(seg)
        # 26/11 (the user: "it shows a fixed distance under 10 cm with nobody near: control points from the upper part of link 2 / joint 3
        # on?"): cp_from, the fraction of p0 -> p1 where the control points start (0 = the whole capsule, as before). The shoulder and the
        # lower upper arm sit a few cm from the stand the robot is mounted on (not in the robot mask): their minimum was always the stand
        c0 = float(seg.get('cp_from', 0.0))
        alphas = [c0 + a * (1.0 - c0) for a in control_point_alphas(n_cp)]
        if seg.get('cp_at') is not None:   # 26/11: the points at these fractions of p0 -> p1 (e.g. [1.0] the end of the link only)
            alphas = [float(a) for a in seg['cp_at']][:n_cp]
        for k, a in enumerate(alphas):
            p = p0 + a * (p1 - p0)
            out.append({
                'point': p, 'position': p,
                'seg_idx': int(seg.get('seg_idx', i)), 'cp_idx': k,
                'radius': float(seg.get('radius', 0.0)),
                'start_link': link, 'end_link': link,
                'name': f'{link}_cp_{k}', 'source_capsule': link,
            })
    return out


# ── Limits ───────────────────────────────────────────────────────────────────


