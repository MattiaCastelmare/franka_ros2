"""Declare a ROS 2 parameter, read it back, validate it (range, choices), return the typed value. A bad value logs
at ERROR and raises ValueError, so the node stops at construction instead of running with it. __init__ only."""

from __future__ import annotations

from typing import Any, Optional, Sequence

from rclpy.node import Node


def _fail(node: Node, name: str, value: Any, expected: str) -> None:
    """Log the bad value at ERROR and raise ValueError."""
    msg = (f'parameter "{name}": invalid value {value!r} — expected {expected}')
    node.get_logger().error(msg)
    raise ValueError(msg)


def declare_int(
    node: Node,
    name: str,
    default: int,
    *,
    minimum: Optional[int] = None,
    maximum: Optional[int] = None,
    positive: bool = False,
    description: str = '',
) -> int:
    """Integer parameter within [minimum, maximum] (None = unbounded), > 0 with positive=True."""
    node.declare_parameter(name, int(default))
    value = int(node.get_parameter(name).value)
    if positive and value <= 0:
        _fail(node, name, value, 'a strictly positive integer')
    if minimum is not None and value < minimum:
        _fail(node, name, value, f'>= {minimum}')
    if maximum is not None and value > maximum:
        _fail(node, name, value, f'<= {maximum}')
    return value


def declare_bool(node: Node, name: str, default: bool,
                 *, description: str = '') -> bool:
    """Boolean parameter."""
    node.declare_parameter(name, bool(default))
    return bool(node.get_parameter(name).value)


def declare_str(
    node: Node,
    name: str,
    default: str,
    *,
    allow_empty: bool = False,
    choices: Optional[Sequence[str]] = None,
    description: str = '',
) -> str:
    """String parameter; empty rejected unless allow_empty, restricted to choices when given."""
    node.declare_parameter(name, str(default))
    value = str(node.get_parameter(name).value)
    if not allow_empty and not value.strip():
        _fail(node, name, value, 'a non-empty string')
    if choices is not None and value not in choices:
        _fail(node, name, value, f'one of {list(choices)}')
    return value


# ── Bulk declaration ─────────────────────────────────────────────────────────



_NO_DEFAULT = object()


def yaml_params(node: Node, config: str, prefix: str = ''):
    """par(name[, default]) for a node whose parameter values live in config/params/<config>.yaml.

    par(name) declares the ROS parameter with the YAML value (a launch / command-line override wins as usual); a name
    missing from the YAML stops the node at construction. A default is passed only when it is computed (model paths,
    a value derived from another parameter). prefix (28/11): the parameters declared as <prefix><name>, for a part hosted by
    another node (d455_object in object_in_hand: d455.zoom ...)."""
    import os
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'params', f'{config}.yaml')
    with open(path) as fh:
        values = yaml.safe_load(fh) or {}

    def par(name, default=_NO_DEFAULT):
        if default is _NO_DEFAULT:
            if name not in values:
                raise KeyError(f'parameter {name!r} missing from {path}')
            default = values[name]
        return node.declare_parameter(prefix + name, default).value
    return par
