"""12/12/2026: which lines of the robot's pipeline a twin run executes (the refactoring's dead-code check, no coverage package in the
container). GRASP_SIM_LINE_TRACE=<dir>: every Python process of the run records the executed lines of the files whose path contains
LINE_TRACE_PART (comma list, default franka_thales_experiments/,franka_experiments/) and writes <dir>/<pid>.json every 30 s and at exit. Off (not imported) without
the variable; tracing changes timing only, and lockstep runs are timing-independent."""
import atexit
import json
import os
import sys
import threading
import time

OUT = os.environ['GRASP_SIM_LINE_TRACE']
PARTS = tuple(os.environ.get('LINE_TRACE_PART', 'franka_thales_experiments/,franka_experiments/').split(','))
_lines = {}       # file -> set of line numbers
_wanted = {}      # code file name -> bool (cache)


def _local(frame, event, arg):
    if event == 'line':
        _lines[frame.f_code.co_filename].add(frame.f_lineno)
    return _local


def _global(frame, event, arg):
    f = frame.f_code.co_filename
    w = _wanted.get(f)
    if w is None:
        w = _wanted[f] = any(p in f for p in PARTS)
        if w:
            _lines.setdefault(f, set())
    if not w:
        return None
    _lines[f].add(frame.f_lineno)
    return _local


def _dump():
    try:
        os.makedirs(OUT, exist_ok=True)
        data = {'argv': sys.argv, 'lines': {f: sorted(v) for f, v in list(_lines.items())}}
        tmp = os.path.join(OUT, f'{os.getpid()}.json.tmp')
        with open(tmp, 'w') as fh:
            json.dump(data, fh)
        os.replace(tmp, os.path.join(OUT, f'{os.getpid()}.json'))
    except Exception:   # noqa: BLE001  never break the run for the trace
        pass


def _periodic():
    while True:
        time.sleep(30.0)
        _dump()


sys.settrace(_global)
threading.settrace(_global)
atexit.register(_dump)
threading.Thread(target=_periodic, daemon=True).start()
