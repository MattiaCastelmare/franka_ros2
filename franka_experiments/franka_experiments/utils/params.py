"""Declaration and validation of ROS 2 node parameters.

:func:`declare_float`, :func:`declare_int`, :func:`declare_bool`, :func:`declare_str`, :func:`declare_vec` and
:func:`declare_from_spec` (a whole block from a table) declare the parameter (visible in ``ros2 param list``,
overridable from a launch file), read it back, validate it and return the typed value. A bad value is logged at
ERROR (name, value, expected range) and raises :class:`ValueError`: the node dies at construction rather than run on
a bad gain. No file reading here (callers pass resolved defaults); all of it runs once, in ``__init__``.
"""

from __future__ import annotations

from typing import Any, Optional, Sequence

from rclpy.node import Node


def _fail(node: Node, name: str, value: Any, expected: str) -> None:
    """Log at ERROR and raise :class:`ValueError` for a bad parameter value.

    Args:
        node: Node whose logger reports the failure.
        name: Parameter name, as declared.
        value: The value actually received.
        expected: Human-readable description of what was expected.

    Raises:
        ValueError: Always.
    """
    msg = (f'parameter "{name}": invalid value {value!r} — expected {expected}')
    node.get_logger().error(msg)
    raise ValueError(msg)


def declare_float(
    node: Node,
    name: str,
    default: float,
    *,
    minimum: Optional[float] = None,
    maximum: Optional[float] = None,
    positive: bool = False,
    description: str = '',
) -> float:
    """Declare a float parameter, validate it, and return it.

    Args:
        node: Node to declare the parameter on.
        name: Parameter name.
        default: Value used when nothing overrides it.
        minimum: Inclusive lower bound, or ``None`` for unbounded.
        maximum: Inclusive upper bound, or ``None`` for unbounded.
        positive: When True, require ``value > 0`` (stricter than ``minimum=0``).
        description: Free-text description shown by ``ros2 param describe``.

    Returns:
        The validated parameter value.

    Raises:
        ValueError: If the value is not finite, not positive when required, or
            outside ``[minimum, maximum]``.
    """
    node.declare_parameter(name, float(default))
    value = float(node.get_parameter(name).value)
    if value != value or value in (float('inf'), float('-inf')):
        _fail(node, name, value, 'a finite number')
    if positive and value <= 0.0:
        _fail(node, name, value, 'a strictly positive number')
    if minimum is not None and value < minimum:
        _fail(node, name, value, f'>= {minimum}')
    if maximum is not None and value > maximum:
        _fail(node, name, value, f'<= {maximum}')
    return value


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
    """Declare an integer parameter, validate it, and return it.

    Args:
        node: Node to declare the parameter on.
        name: Parameter name.
        default: Value used when nothing overrides it.
        minimum: Inclusive lower bound, or ``None`` for unbounded.
        maximum: Inclusive upper bound, or ``None`` for unbounded.
        positive: When True, require ``value > 0``.
        description: Free-text description shown by ``ros2 param describe``.

    Returns:
        The validated parameter value.

    Raises:
        ValueError: If the value is out of range.
    """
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
    """Declare a boolean parameter and return it.

    Args:
        node: Node to declare the parameter on.
        name: Parameter name.
        default: Value used when nothing overrides it.
        description: Free-text description shown by ``ros2 param describe``.

    Returns:
        The parameter value.
    """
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
    """Declare a string parameter, validate it, and return it.

    Args:
        node: Node to declare the parameter on.
        name: Parameter name.
        default: Value used when nothing overrides it.
        allow_empty: When False (the default), an empty string is rejected —
            use this for frame names and topic names.
        choices: When given, the value must be one of these.
        description: Free-text description shown by ``ros2 param describe``.

    Returns:
        The validated parameter value.

    Raises:
        ValueError: If the value is empty when not allowed, or not in
            ``choices``.
    """
    node.declare_parameter(name, str(default))
    value = str(node.get_parameter(name).value)
    if not allow_empty and not value.strip():
        _fail(node, name, value, 'a non-empty string')
    if choices is not None and value not in choices:
        _fail(node, name, value, f'one of {list(choices)}')
    return value


def declare_vec(
    node: Node,
    name: str,
    default: Sequence[float],
    *,
    length: Optional[int] = None,
    description: str = '',
) -> list[float]:
    """Declare a float-list parameter, validate its length, and return it.

    Args:
        node: Node to declare the parameter on.
        name: Parameter name.
        default: Value used when nothing overrides it.
        length: Required number of elements, or ``None`` to accept any length.
        description: Free-text description shown by ``ros2 param describe``.

    Returns:
        The validated parameter value as a list of floats.

    Raises:
        ValueError: If the length does not match ``length``, or an element is
            not finite.
    """
    node.declare_parameter(name, [float(v) for v in default])
    value = [float(v) for v in node.get_parameter(name).value]
    if length is not None and len(value) != length:
        _fail(node, name, value, f'exactly {length} elements')
    for v in value:
        if v != v or v in (float('inf'), float('-inf')):
            _fail(node, name, value, 'all elements finite')
    return value


# ── Bulk declaration ─────────────────────────────────────────────────────────

def declare_from_spec(node: Node, values: dict, spec: dict,
                      source: str = ''):
    """Declare an entire parameter block from a table, return it as an object.

    The YAML is the ONLY source of truth: a key missing from *values* raises, naming the key (node-side defaults
    duplicated the YAML and silently drifted from it).

    Args:
        node: Node to declare the parameters on.
        values: Already-loaded configuration block (e.g. ``cfg['params']``).
        source: Path the values were read from, quoted in the failure message (the INSTALLED file is the one that
            matters).
        call sites read ``P.k0_cbf`` instead of ``self._k0`` — the parameter's
        real name, greppable against the YAML and against ``ros2 param list``.

    Raises:
        KeyError: a spec entry has no value in *values*.
        ValueError: a value fails its declared bounds (from the ``declare_*``
            helper, which logs the parameter name first).
    """
    from types import SimpleNamespace

    fn = {'float': declare_float, 'int': declare_int,
          'bool': declare_bool, 'str': declare_str}
    cast = {'float': float, 'int': int, 'bool': bool, 'str': str}
    missing = [k for k in spec if k not in values]
    if missing:
        # Log BEFORE raising. A bare exception out of __init__ dies on the
        # launch's stderr with the node's own logger never used, so the node's
        # tag never appears in the log and the failure reads as "the node
        # simply is not there" — which is exactly how this was first seen.
        msg = (f'{node.get_name()}: {len(missing)} parameter(s) missing from '
               f'{source or "the config file"}:\n  '
               + '\n  '.join(sorted(missing))
               + '\n\nThere are no node-side defaults to fall back on, by '
                 'design — the YAML is the single source of truth. If those '
                 'keys DO exist in the source tree, the INSTALLED copy is '
                 'stale: rebuild the package so the new config is installed '
                 '(colcon build --packages-select franka_experiments), or use '
                 '--symlink-install so config edits take effect without one.')
        node.get_logger().error(msg)
        raise KeyError(msg)
    out = {}
    for name, (kind, kwargs) in spec.items():
        out[name] = fn[kind](node, name, cast[kind](values[name]), **kwargs)
    return SimpleNamespace(**out)
