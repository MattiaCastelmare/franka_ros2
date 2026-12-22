"""22/12/2026: a quiet voice is kept only when it says the robot's name and a known command (voice_whisper quiet_command_min_support)."""
from franka_thales_experiments.nodes.voice_whisper import named_command


def test_name_and_command():
    for t in ('Franka, follow.', 'Franka, gesture.', 'Franka, go home.', 'Franka, inspect there.', 'Franka, take it.'):
        assert named_command(t), t


def test_talk_is_not():
    for t in ('Follow.', 'I think I just do.', 'Franka,', "I'm going to do well.", 'Kuka, gesture.', ''):
        assert not named_command(t), t
