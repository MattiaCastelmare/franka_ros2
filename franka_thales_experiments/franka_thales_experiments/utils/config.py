"""Configuration files of the package read into dicts / arrays (blocking file I/O: call from __init__ only).

load_package_config(name): config/fr3_<name>.yaml from the package share; load_config_file(path): any YAML by
path; load_launch_defaults / load_robot_defaults: config/launch_defaults.yaml; load_extrinsics: camera -> base
(R, t); load_camera_info_yaml: CameraInfo dumps (multi-document)."""

from __future__ import annotations

import os
from typing import Any, Dict, Optional, Tuple

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory


def load_package_config(name: str) -> dict:
    """config/fr3_<name>.yaml of the package share, e.g. 'control' -> config/fr3_control.yaml."""
    pkg_share = get_package_share_directory('franka_thales_experiments')
    filename = os.path.join(pkg_share, 'config', f'fr3_{name}.yaml')
    with open(filename, 'r') as f:
        data = yaml.safe_load(f)
    return data


def load_config_file(path: str) -> dict:
    """A YAML file by absolute path."""
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def load_extrinsics(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Camera extrinsics from a YAML with translation (x, y, z) and rotation (quaternion x, y, z, w): (R, t), camera -> base."""
    with open(path, 'r') as f:
        data = yaml.safe_load(f)

    tx = data['translation']['x']
    ty = data['translation']['y']
    tz = data['translation']['z']

    qx = data['rotation']['x']
    qy = data['rotation']['y']
    qz = data['rotation']['z']
    qw = data['rotation']['w']

    R = np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=float)

    return R, np.array([tx, ty, tz], dtype=float)


def load_camera_info_yaml(
    path: str,
    required_keys: Tuple[str, ...] = ("k",),
) -> Optional[Dict[str, Any]]:
    """First document of a CameraInfo YAML dump (may hold '---' separators) that is a dict with all required_keys, else None."""
    with open(path, "r") as fh:
        for doc in yaml.safe_load_all(fh):
            if not isinstance(doc, dict):
                continue
            if all(key in doc for key in required_keys):
                return doc
    return None


def load_robot_defaults() -> Tuple[dict, str]:
    """``config/launch_defaults.yaml`` (the robot namespace), every value a string. Never raises."""
    defaults = {'namespace': ''}
    loaded, path = load_launch_defaults()
    defaults.update({k: loaded[k] for k in defaults if k in loaded})
    return defaults, path


def load_launch_defaults() -> Tuple[dict, str]:
    """(defaults, path) from config/launch_defaults.yaml, values as strings. Never raises: on failure a warning and {}."""
    defaults = {}  # empty → callers fall back to their own hardcoded values
    defaults_path = '<not found>'

    try:
        pkg_share = get_package_share_directory('franka_thales_experiments')
        defaults_path = os.path.join(pkg_share, 'config', 'launch_defaults.yaml')
        with open(defaults_path, 'r') as fh:
            raw = yaml.safe_load(fh) or {}
        # Normalise: bools → 'true'/'false', everything else → str
        for k, v in raw.items():
            if isinstance(v, bool):
                defaults[k] = 'true' if v else 'false'
            else:
                defaults[k] = str(v)
    except Exception as exc:  # noqa: BLE001
        print(f'[load_launch_defaults] WARN: could not read '
              f'{defaults_path}: {exc} — helpers will use hard-coded defaults.')

    return defaults, defaults_path




