"""start_track_err_max launch argument (2026-12-01, F-8-127): default = the supervisor's own 0.02 m,
forwarded to episode_supervisor only with episode_start:=phase."""
import importlib.util
import os
import re

HERE = os.path.dirname(__file__)
SRC = os.path.join(HERE, '..', 'launch', 'gz_cbf_stack.launch.py')
spec = importlib.util.spec_from_file_location('gz_cbf_stack_launch_tol', SRC)
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)


def test_default_equals_supervisor_default():
    assert float(L._ARGS['start_track_err_max'][0]) == 0.02
    sup = open(os.path.join(HERE, '..', 'scripts', 'episode_supervisor.py')).read()
    assert "dp('start_track_err_max', 0.02)" in sup


def test_forwarded_only_in_phase_mode():
    src = open(SRC).read()
    blocks = re.findall(r"\*\*\(\{'start_mode': 'phase'.*?if episode_start == 'phase' else \{\}\)", src, re.S)
    assert len(blocks) == 1 and "'start_track_err_max': float(p['start_track_err_max'])" in blocks[0]
