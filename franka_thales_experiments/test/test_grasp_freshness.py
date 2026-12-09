"""12/11/2026 lab demo (bag lab_voice_20261112_173030): no grasp pose in the whole run because the hand + object message was invalid whenever
the D405 detection was newer than the hand state. The rule must not depend on which of the two is late."""
import ast
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'franka_thales_experiments', 'utils', 'object_detection.py')     # observation_fresh
NODE = os.path.join(HERE, '..', 'franka_thales_experiments', 'nodes', 'object_in_hand.py')  # the node that uses it


def load():
    tree = ast.parse(open(SRC).read())
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'observation_fresh')
    ns = {}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), SRC, 'exec'), ns)  # the function alone: no ROS, no network to load
    return ns['observation_fresh']


def test_detection_newer_than_state_counts():
    fresh = load()
    # the demo: state stamp 39 ms (median) older than the D405 detection
    assert fresh(100.000, 100.039, 0.6)
    assert fresh(100.000, 100.061, 0.6)


def test_detection_older_than_state_counts():
    assert load()(100.3, 100.0, 0.6)


def test_stale_or_missing_detection_does_not_count():
    fresh = load()
    assert not fresh(101.0, 100.0, 0.6)
    assert not fresh(100.0, 101.0, 0.6)
    assert not fresh(100.0, None, 0.6)


def test_on_state_uses_the_symmetric_rule():
    src = open(NODE).read()
    assert 'observation_fresh(t, self.observed, self.hold_s)' in src
    assert '0 <= t - self.observed' not in src
