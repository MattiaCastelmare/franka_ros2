"""Worker threads at the Ctrl-C (13/11/2026, start-up self-test: a Traceback of d455_object's worker in the log of a clean stop).
rclpy closes the context while a node's own threads (YOLO, IK, tracker workers) may still publish: the exception they raise then is
not a fault. install() makes threading print a thread's exception only while rclpy is still running; after the shutdown it is dropped."""
import threading

import rclpy

_default = threading.excepthook


def _hook(args):
    try:
        alive = rclpy.ok()
    except Exception:  # noqa: BLE001 - the context itself may be gone
        alive = False
    if alive:
        _default(args)


def install():
    threading.excepthook = _hook


def still_running(grace_s=0.5):
    """For a node's main(): an exception out of spin() is a real fault only if rclpy is still running grace_s later. At the Ctrl-C a
    subscription take can fail ("Unable to convert call argument to Python object") a moment BEFORE rclpy marks the context as shut down
    (13/11 self-test: ruckig_follower "process has died" at a clean stop)."""
    import time
    t_end = time.monotonic() + grace_s
    while rclpy.ok() and time.monotonic() < t_end:
        time.sleep(0.02)
    if rclpy.ok():
        return True
    # the executor's handler left unfinished by that race is reported at exit as "coroutine ... was never awaited": same race, no fault
    import warnings
    warnings.filterwarnings('ignore', message='coroutine .* was never awaited', category=RuntimeWarning)
    return False
