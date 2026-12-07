"""Node lifecycle and topic-name resolution at runtime.

OWNS
----
What a *running* node needs from the ROS graph, independent of any domain:

* :func:`run_node_main` / :func:`teardown` — the spin/shutdown boilerplate every
  ``main()`` in this package uses
* :func:`get_namespace_from_config` and the ``resolve_*_topic`` family —
  turning the bringup namespace into concrete topic names

DOES NOT OWN
------------
* Launch-time composition (argument declaration, controller YAML generation) —
  that is ``utils.launch_support``.
* Reading YAML off disk — that is ``utils.config``.
* Parameter declaration/validation — that is ``utils.params``.

Hot-path note: nothing here runs inside a timer or subscription callback.
``run_node_main`` is called once per process; the resolvers run in ``__init__``.

Moved out of ``utils.ros`` in Phase 2; the bodies are byte-identical relocations
and every symbol is still importable from ``utils.ros``.
"""

from __future__ import annotations

import os
import signal
import threading
import time
from typing import Any, Callable, Optional, Sequence

import yaml

import rclpy
import rclpy.executors
from rclpy.node import Node

from .constants import AVOIDANCE_TOPIC_SUFFIX, TRACKING_TOPIC_SUFFIX
from .config import load_franka_config_defaults  # noqa: F401


def get_namespace_from_config(robot_key: str = 'ROBOT1') -> str:
    """Read namespace from ``franka_bringup/config/franka.config.yaml``.

    Returns the namespace string, or ``''`` if not found / any error.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        bringup_share = get_package_share_directory('franka_bringup')
        config_path = os.path.join(
            bringup_share, 'config', 'franka.config.yaml')
        with open(config_path, 'r') as fh:
            config = yaml.safe_load(fh)
        if config and robot_key in config:
            return str(config[robot_key].get('namespace', '')).strip()
    except Exception:  # noqa: BLE001
        pass
    return ''

def build_namespaced_topic(suffix: str, robot_key: str = 'ROBOT1') -> str:
    """Prefix *suffix* with ``/<ns>/`` if a namespace is configured."""
    ns = get_namespace_from_config(robot_key)
    if ns:
        return f'/{ns}/{suffix}'
    return f'/{suffix}'


_RT_CONTROLLER_NAME: str = 'rt_velocity_executor_controller'

def resolve_tracking_topic(robot_key: str = 'ROBOT1') -> str:
    """Auto-detect namespace → build ``tracking_qdot`` topic."""
    return build_namespaced_topic(TRACKING_TOPIC_SUFFIX, robot_key)

def resolve_avoidance_topic(robot_key: str = 'ROBOT1') -> str:
    """Auto-detect namespace → build ``avoidance_qdot`` topic."""
    return build_namespaced_topic(AVOIDANCE_TOPIC_SUFFIX, robot_key)

def resolve_topic_with_deprecated_alias(
    node: Node,
    new_param: str,
    deprecated_param: str,
    default_value: str,
) -> str:
    """Resolve a topic parameter honouring a deprecated alias.

    If *deprecated_param* is set and *new_param* still equals *default_value*,
    the deprecated value wins (with a deprecation warning).
    """
    new_val: str = node.get_parameter(new_param).value
    old_val: str = node.get_parameter(deprecated_param).value
    if old_val:
        node.get_logger().warn(
            f"Parameter '{deprecated_param}' is DEPRECATED — "
            f"use '{new_param}' instead.")
        if new_val == default_value:
            return old_val
    return new_val

SECOND_SIGINT_S = 1.0   # [s] a SIGINT this soon after the first is the same Ctrl-C (see run_node_main)
TEARDOWN_STEP_S = 2.0   # [s] at most per shutdown step (teardown)


def run_node_main(
    node_factory: Callable[[], Node],
    args: Optional[Sequence[str]] = None,
) -> None:
    """Executor-based main loop for nodes with ``done`` flag + ``request_stop``.

    The node returned by *node_factory* must expose:

    * ``done: bool`` — set to ``True`` when the node is finished.
    * ``request_stop()`` — called on the first Ctrl-C (SIGINT).
    """
    # Ctrl-C is a flag, never an exception (7/12/2026, twin runs): a KeyboardInterrupt raised inside
    # rclpy's C++ message conversion comes out as "RuntimeError: Unable to convert call argument", which
    # skipped request_stop (no brake) and could leave a handle in use for ever. The handler is installed
    # explicitly, also because a process started in the background by a script (`ros2 launch ... &`)
    # inherits SIGINT ignored. One Ctrl-C in a terminal reaches the node twice (the terminal's SIGINT to
    # the process group and the one ros2 launch forwards): a SIGINT within SECOND_SIGINT_S of the first is
    # the same one; a later one exits at once, without waiting for the brake.
    sigint = {'first': None, 'exit': False}

    def _on_sigint(signum, frame):
        now = time.monotonic()
        if sigint['first'] is None:
            sigint['first'] = now
        elif now - sigint['first'] > SECOND_SIGINT_S:
            sigint['exit'] = True

    signal.signal(signal.SIGINT, _on_sigint)
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = node_factory()

    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)

    stopping = False
    try:
        while rclpy.ok() and not node.done and not sigint['exit']:
            if sigint['first'] is not None and not stopping:
                stopping = True
                node.request_stop()     # the node brakes, then sets done
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:           # only from code that raises it itself
        pass
    finally:
        try:
            executor.remove_node(node)
        except (KeyboardInterrupt, Exception):
            pass
        teardown(node)


def spin_quietly(node: Node, executor=None) -> None:
    """Spin *node* (or *executor*) until Ctrl-C or shutdown. What a shutdown raises ends it quietly:
    KeyboardInterrupt, ExternalShutdownException, or any error once the context is gone (spin can also
    meet the invalidated context as an RCLError, 7/12/2026 twin); another error is raised."""
    try:
        if executor is None:
            rclpy.spin(node)
        else:
            executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        if rclpy.ok():
            raise


def teardown(node: Node, before: Optional[Callable[[], Any]] = None) -> None:
    """Run *before* (the node's own cleanup), destroy *node* and shut rclpy down: best effort, no
    exceptions and no traceback.

    A Ctrl-C reaches every node twice (the terminal's SIGINT to the process group, then the one
    ros2 launch forwards), and rclpy delivers its KeyboardInterrupt after it has already shut the
    context down: either can land inside destroy_node (7/12/2026 twin runs: tracebacks from
    destroy_node / destroy_when_not_in_use in 7 nodes at every shutdown). They are swallowed here,
    each step still runs (kuka-thales 595ad22 did the same with Exception only).
    """
    for step in (before, node.destroy_node, rclpy.try_shutdown):
        if step is not None:
            _bounded(step, TEARDOWN_STEP_S)


def _bounded(step: Callable[[], Any], timeout_s: float) -> None:
    """Run step in a daemon thread for at most timeout_s, swallowing whatever it raises: a destroy_node
    whose spin was interrupted can wait for ever on a handle left in use (7/12/2026 twin: the launch hung
    20 s+ on human_distance). A KeyboardInterrupt in the wait just moves on."""
    def run():
        try:
            step()
        except BaseException:  # noqa: BLE001
            pass
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    try:
        thread.join(timeout_s)
    except KeyboardInterrupt:
        pass


# MOVED here from nodes/experiment_logger.py (Phase 3): ROS time and
# message marshalling belong with the other runtime helpers. Bodies
# unchanged; names kept (leading underscore included) so no call site moves.
import math  # noqa: E402
import numpy as np  # noqa: E402
from typing import Sequence  # noqa: E402

from .constants import NUM_JOINTS  # noqa: E402


def _now_sec(node: Node) -> float:
    return node.get_clock().now().nanoseconds * 1e-9


def _stamp_to_sec(msg_stamp, fallback: float) -> float:
    sec = float(msg_stamp.sec) + float(msg_stamp.nanosec) * 1e-9
    return sec if sec > 0.0 else fallback


def _as_list7(data: Sequence[float]) -> np.ndarray:
    arr = np.full(NUM_JOINTS, np.nan, dtype=float)
    n = min(NUM_JOINTS, len(data))
    if n > 0:
        arr[:n] = np.asarray(data[:n], dtype=float)
    return arr
