"""23/12/2026: a republished grasp does not follow the palm's noise (grasp_pose_base.on_palm, republish_still_m)."""
import ast
import os
import types

import numpy as np

SRC = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'grasp_pose_base.py')


def palm_move():
    for c in ast.parse(open(SRC).read()).body:
        if isinstance(c, ast.ClassDef):
            for f in c.body:
                if isinstance(f, ast.FunctionDef) and f.name == '_palm_move':
                    ns = {'np': np}
                    exec(compile(ast.Module([f], []), SRC, 'exec'), ns)
                    return ns['_palm_move']
    raise AssertionError('no _palm_move')


def test_off_follows_the_palm_as_before():
    d = np.array([0.004, 0.0, -0.002])
    assert np.allclose(palm_move()(types.SimpleNamespace(republish_still=0.0), d), d)


def test_noise_is_ignored_and_a_real_motion_followed():
    n = types.SimpleNamespace(republish_still=0.06)
    assert np.allclose(palm_move()(n, np.array([0.02, 0.03, 0.01])), 0.0)
    assert np.allclose(palm_move()(n, np.array([0.08, 0.0, 0.0])), [0.08, 0.0, 0.0])
