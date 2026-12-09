"""Topic names from the robot namespace (config/launch_defaults.yaml) and small runtime helpers. __init__ only."""

from __future__ import annotations




from .config import load_robot_defaults  # noqa: F401


def get_namespace_from_config(robot_key: str = 'ROBOT1') -> str:
    """Robot namespace from ``config/launch_defaults.yaml`` (``namespace``), or ``''``.

    ``robot_key`` is kept for the Franka signature (franka.config.yaml had one entry per robot).
    """
    try:
        return str(load_robot_defaults()[0].get('namespace', '')).strip().strip('/')
    except Exception:  # noqa: BLE001
        return ''


_RT_CONTROLLER_NAME: str = 'rt_velocity_executor_controller'


