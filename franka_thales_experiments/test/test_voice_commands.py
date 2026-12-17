"""Wake words and intents of the voice commands (no ROS, no audio)."""
import pytest

from franka_thales_experiments.utils.voice_parsing import parse


@pytest.mark.parametrize('text, intent', [
    ('Hey robot, follow me.', 'follow'),
    ('Hey robot, following.', 'follow'),
    ('Hey robot: grasping', 'grasp'),
    ('hey robot follow my hand', 'follow'),
    ('Hey, robot: take it', 'grasp'),
    ('Hey robots, grasp the object', 'grasp'),
    ('Hey robot, pick this up', 'grasp'),
    ('Hey robot, stop grasping.', 'grasp_off'),
    ("Hey robot, don't take it", 'grasp_off'),
    ('Hey robot, stop following', 'stop'),
    ('Hey robot, stop!', 'stop'),
    ('Okay robot, wait', 'stop'),
    ('Hey rabbit, give it to me', 'give'),
    ('Hey robot, hand me the object', 'give'),
    ('Hey robot, go home', 'home'),
    ('Hey robot, continue', 'resume'),
    ('Hey robot, what are you doing?', 'status'),
    ('Robot, stop', 'stop'),
    ('Hey robot.', 'wake'),
    ('Hey robot, make me a coffee', 'unknown'),
])
def test_with_wake_words(text, intent):
    assert parse(text)[0] == intent


@pytest.mark.parametrize('text', ['I will take the robot arm home', 'please give it to me', 'to follow the an object',
                                  'I was following the discussion'])
def test_ignored_without_wake_words(text):
    # talk (more than 2 words) never starts anything without the name
    assert parse(text)[0] is None


@pytest.mark.parametrize('text, intent', [('follow me', 'follow'), ('take it', 'grasp'), ('Follow.', 'follow'), ('Okay. Follow', 'follow'),
                                          ('Follow. Follow.', 'follow'), ('Franca, follow.', 'follow')])
def test_bare_short_commands(text, intent):
    # 13/11 lab: 6 "follow" said before one was taken with the name required: a command of at most 2 words counts alone
    assert parse(text)[0] == intent


def test_any_stop_stops():
    # 11/11: a stop anywhere stops (the safe side), also inside a long sentence
    assert parse('we should stop the experiment now')[0] == 'stop'


def test_stop_alone_is_obeyed():
    assert parse('Stop!')[0] == 'stop'
    assert parse('stop it')[0] == 'stop'
    assert parse('Stop stop stop stop stop stop')[0] == 'stop'  # the recogniser repeating itself
    assert parse('Stop!', stop_without_wake=False)[0] is None


def test_command_after_a_bare_wake():
    assert parse('follow me', awake=True)[0] == 'follow'
    assert parse('uh what', awake=True)[0] == 'unknown'


def test_single_words_without_wake_only_when_allowed():
    assert parse('Grasping.')[0] == 'grasp'  # 13/11: a bare one-word command counts
    assert parse('Grasping.', require_wake=False)[0] == 'grasp'
    assert parse('Following', require_wake=False)[0] == 'follow'
    assert parse('I was following the discussion', require_wake=False)[0] is None


def test_franka_followed_is_follow():
    """22/11 (171304 replay at 270 s: "Franka followed." got "Sorry, I did not understand")"""
    assert parse('Franka followed.', require_wake=True, bare_commands=False)[0] == 'follow'


def test_two_commands_in_one_utterance():
    # 22/11 (171304 at 445 s): "Franka, stop. Franka, release." = stop, then give
    from franka_thales_experiments.utils.voice_parsing import split_commands
    segs = split_commands('Franka, stop. Franka, release.', bare_commands=False)
    assert [parse(x, require_wake=True, bare_commands=False)[0] for x in segs] == ['stop', 'give']
    assert len(split_commands('Franka, follow. Franka, grasp.')) == 2
    # talk with a name-like word, or one command with the name once: one utterance
    assert split_commands('I want to look at the robot over there') == ['I want to look at the robot over there']
    assert split_commands('Franka, go home.') == ['Franka, go home.']
    assert split_commands('Franka, follow. Franka.') == ['Franka, follow. Franka.']


def test_grasp_labels():
    # 22/11: the user's outcome of the last attempt; never a grasp start or stop
    for t in ('Franka, good grasp.', 'Franka, grasp ok.', "Franka, it's taken."):
        assert parse(t, require_wake=True, bare_commands=False)[0] == 'label_good', t
    for t in ('Franka, no grasp.', 'Franka, bad grasp.', 'Franka, missed grasp.', 'Franka, not taken.'):
        assert parse(t, require_wake=True, bare_commands=False)[0] == 'label_bad', t
    assert parse('Franka, do not grasp.', require_wake=True, bare_commands=False)[0] == 'grasp_off'
    assert parse('Franka, grasp.', require_wake=True, bare_commands=False)[0] == 'grasp'


@pytest.mark.parametrize('command', ['follow', 'grasp', 'give', 'home', 'gesture'])
def test_other_robot_never_starts_franka(command):
    for awake in (False, True):
        for require_wake in (False, True):
            assert parse('Kuka, ' + command, awake=awake, require_wake=require_wake)[0] is None
    assert parse('Kuka, stop')[0] == 'stop'


def test_stop_cancels_the_grasp_waiting_for_feedback(monkeypatch):
    from unittest.mock import Mock
    rclpy = pytest.importorskip('rclpy')
    from std_msgs.msg import String
    from franka_thales_experiments.nodes.voice_commands import make_node

    # No executor, no microphone, and no commands published on the ROS graph.
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=[])
    try:
        node = make_node()
        node.cmd_pub, node.say = Mock(), Mock()
        node.on_world(String(data='{"gripper":"unknown"}'))
        node.on_text(String(data='Franka, grasp'))
        assert node.pending is not None
        node.on_text(String(data='Stop'))
        node.on_world(String(data='{"gripper":"armed"}'))
        assert node.pending is None
        assert [call.args[0].data for call in node.cmd_pub.publish.call_args_list] == ['stop']
    finally:
        if 'node' in locals():
            node.destroy_node()
        rclpy.try_shutdown()
