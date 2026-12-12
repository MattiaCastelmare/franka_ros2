"""voice_commander's world state: the readings, the debounce, when it is published."""

from franka_experiments.voice import world_state as ws

BASE = dict(robot='active', control='position', task='running', person='far', safety='nominal')


def test_readings():
    assert ws.robot_of(True, 'active') == 'active'
    assert ws.robot_of(True, 'reconnecting') == 'reconnecting'      # joint states still flow while it reconnects
    assert ws.robot_of(False, 'failed: joint_5') == 'failed'
    assert ws.robot_of(False, '') == 'down'
    assert ws.control_of('running', 'mode', 'position') == 'switching'
    assert ws.control_of('idle', None, 'hand_guiding') == 'hand_guiding'
    assert ws.control_of('idle', None, 'unknown') == 'unknown'
    assert ws.task_of('running', 'task', False, False) == 'running'
    assert ws.task_of('running', 'task', True, True) == 'paused'     # a pause wins over lost
    assert ws.task_of('running', 'task', False, True) == 'lost'
    assert ws.task_of('halting', 'task', False, False) == 'ending'
    assert ws.task_of('running', 'pose', False, False) == 'pose'
    assert ws.task_of('idle', 'task', False, True) == 'none'
    assert ws.person_of(None, 0.7) == 'unseen'
    assert ws.person_of(float('inf'), 0.7) == 'unseen'
    assert ws.person_of(0.5, 0.7) == 'near'
    assert ws.safety_of(False, None) == 'nominal'
    assert ws.safety_of(True, [3, 0.0, 0.0, 0]) == 'avoiding'
    assert ws.safety_of(True, [3, 0.02, 0.0, 0]) == 'slack'
    assert ws.safety_of(False, [0, 0.0, 1.0, 0]) == 'fault'


def test_first_update_is_published_then_only_changes_and_heartbeat():
    w = ws.WorldState(stable_s=0.3, heartbeat_s=1.0)
    assert w.update(0.0, BASE, {'human_m': 1.2}) == {**BASE, 'human_m': 1.2}
    assert w.update(0.1, BASE) is None
    assert w.update(1.0, BASE) == BASE                                # heartbeat
    msg = w.update(1.1, {**BASE, 'task': 'paused'})                    # not debounced: at once
    assert msg['task'] == 'paused'


def test_person_and_safety_change_only_after_stable_s():
    w = ws.WorldState(stable_s=0.3, heartbeat_s=10.0)
    w.update(0.0, BASE)
    near = {**BASE, 'person': 'near'}
    assert w.update(0.1, near) is None
    assert w.update(0.2, BASE) is None                                 # a one-frame blip: forgotten
    assert w.update(0.3, near) is None
    assert w.update(0.5, near) is None
    assert w.update(0.6, near)['person'] == 'near'                     # 0.3 s after it came back
