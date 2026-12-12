"""voice_commander: keyword parsing, phrases, launch supervisor (no audio, no torch)."""

import re
import signal

import numpy as np
import pytest

from franka_experiments.voice.audio import Segmenter
from franka_experiments.voice.supervisor import Supervisor, parse_launch_args
from franka_experiments.voice.vocabulary import PHRASES, announcement, parse_commands


@pytest.mark.parametrize('text, expected', [
    ('Stop.', [('pause',)]),                               # stop = hold, nothing closes
    ('stop stop STOP!', [('pause',)]),
    ('Stopp', [('pause',)]),
    ('Shutdown.', [('shutdown',)]),
    ('shut down', [('shutdown',)]),                       # written apart
    ('Predictive.', [('set', 'commander', 'mpc')]),
    ('Filters', [('set', 'control_mode', 'cbf')]),
    ('nominal', [('set', 'commander', 'pick_place')]),
    ('mpc', [('set', 'commander', 'mpc')]),
    ('circle', [('set', 'task', 'circular')]),
    ('no circle', [('set', 'task', 'pick_place')]),
    ('Tracking.', [('set', 'human', 'true')]),
    ('Track ing.', [('set', 'human', 'true')]),             # written apart
    ('no tracking', [('set', 'human', 'false')]),
    ('without the filter', [('set', 'control_mode', 'nominal')]),
    ("don't use predictive", [('set', 'commander', 'pick_place')]),
    ('no filter tracking', [('set', 'control_mode', 'nominal'), ('set', 'human', 'true')]),
    ('filter no tracking', [('set', 'control_mode', 'cbf'), ('set', 'human', 'false')]),
    # stop first, start last, whatever the order said
    ('Predictive filter, start. Shutdown!', [('shutdown',), ('set', 'commander', 'mpc'),
                                         ('set', 'control_mode', 'cbf'), ('start',)]),
    ('Pause!', []),                                      # not a command since 26/11/2026
    ('stop and pause', [('pause',)]),
    ('Home.', [('goto', 'home')]),
    ('go to work', [('goto', 'work')]),
    ("don't go home", []),
    ('home, actually work', [('goto', 'work')]),        # the last pose said wins
    ('home, no, work', [('goto', 'home')]),             # 'no work' drops work
    ('stop, then home', [('pause',), ('goto', 'home')]),
    ('work and start', [('goto', 'work'), ('start',)]),
    ('Hello there, how are you?', []),
    ('', []),
])
def test_parse_commands(text, expected):
    assert parse_commands(text, wake=False) == expected
    assert parse_commands('Franka, ' + text, wake=True) == expected


@pytest.mark.parametrize('text, expected', [
    ('Franka stop', [('pause',)]),
    ('Franka shutdown', [('shutdown',)]),
    ('Franka, go home.', [('goto', 'home')]),
    ('fran ka start', [('start',)]),                     # written apart
    ('Frankka, stop!', [('pause',)]),                    # small misspelling
    ('stop', []),                                        # no wake word: ignored
    ('I will start it later', []),
    ('start the robot, franka home', [('goto', 'home')]),  # only after the wake word
    ('Franka and.', [('end',)]),                           # Whisper's "end": only as the whole command
    ('Franka pick and place', [('set', 'task', 'pick_place')]),
    ('and', []),
])
def test_wake_word(text, expected):
    assert parse_commands(text, wake=True) == expected


def test_wake_exempt_actions(monkeypatch):
    from franka_experiments.voice import vocabulary
    monkeypatch.setattr(vocabulary.VOCAB, 'wake_exempt', ('shutdown', 'pause'))
    assert parse_commands('stop!', wake=True) == [('pause',)]
    assert parse_commands('shutdown', wake=True) == [('shutdown',)]
    assert parse_commands('stop and start', wake=True) == [('pause',)]
    assert parse_commands('go home', wake=True) == []


def _args(**kw):
    return parse_launch_args([f'{k}:={v}' for k, v in kw.items()])


def test_no_spoken_phrase_parses_as_stop():
    """Utterances over the node's own voice are checked for "stop", "end" and "shutdown" only: it must never
    say them ("paused" would match "pause")."""
    from franka_experiments.voice.vocabulary import VOCAB, missing_phrase
    from franka_experiments.voice.franka_stop import REASONS
    # the FR3 stop reasons with each motion hint (voice/franka_stop.py), the rate warnings (voice/health.py)
    reasons = [f'{r[2]}{h}' for r in REASONS + (('', '', 'halted by the robot', ''),)
               for h in ('', ', joint 5 at its limit', ', the arm was fast', ', joint 2 fast')]
    texts = [p.format(setting=setting, pose=pose, choices=', '.join(VOCAB.choose.values()),
                      settings='Pick and place, MPC, filter, tracking.',
                      names='Camera and controller', reason=reason,
                      text='Warning, camera colour, MPC builds and tracker too slow.', n=3)
             for p in PHRASES.values() for pose in POSES for setting in ('MPC', 'No filter')
             for reason in reasons]
    texts.append(missing_phrase(list(VOCAB.choose)))
    for commander in ('mpc', 'pick_place'):
        for control in ('cbf', 'nominal'):
            for human in ('true', 'false'):
                for task in ('pick_place', 'circular', 'taught'):
                    for mode in ('real', 'sim', 'mock', 'gazebo'):
                        texts.append(announcement(_args(
                            mode=mode, commander=commander, control_mode=control,
                            human=human, task=task)))
    for text in texts:
        for wake in (False, True):
            commands = parse_commands(text, wake=wake)
            assert not {('shutdown',), ('pause',), ('end',)} & set(commands), text
        # nor the wake word: the node must never say a whole command
        from franka_experiments.voice.vocabulary import wake_split
        tokens = re.sub(r'[^a-z]+', ' ', text.lower()).split()
        assert wake_split(tokens) is None, text


def test_announcement():
    text = announcement(_args(mode='real', commander='mpc', control_mode='cbf', task='pick_place',
                              human='true'))
    assert text == 'Real robot, pick and place, MPC, filter, tracking.'
    assert announcement(_args(mode='sim', task='circular')) == 'Simulation, circle.'
    assert announcement(_args(mode='sim')) == 'Simulation.'          # nothing chosen yet


def test_parse_launch_args():
    args = parse_launch_args(['mode:=sim', 'Commander:=x'.lower(), 'sim_obstacle:=[0, 1]'])
    assert args['mode'] == 'sim' and args['sim_obstacle'] == '[0, 1]'
    assert 'control_mode' not in args and 'human' not in args      # no defaults: said by voice
    with pytest.raises(ValueError):
        parse_launch_args(['mode', 'sim'])


POSES = {'home': [-1.5708, -1.5708, 1.5708, 0.0, 1.5708, 0.0],
         'work': [-1.5708, -1.2, 1.4, 0.0, 1.3708, 0.0]}


class FakeProc:
    def __init__(self, cmd):
        self.cmd, self.signals, self.code = cmd, [], None

    def poll(self):
        return self.code

    def send_signal(self, sig):
        self.signals.append(sig)

    def wait(self, timeout=None):
        return self.code


CHOSEN = dict(commander='pick_place', control_mode='nominal', task='pick_place', human='false')


class Harness:
    def __init__(self, chosen=True, **kw):
        kw = {**(CHOSEN if chosen else {}), **kw}
        self.said, self.procs, self.pending = [], [], []
        self.q = None                       # what /joint_states says after the pose launch
        self.pauses = []                    # what went out on /robot_pause
        self.ready = True                   # the robot layer's joint states
        self.exits = 0
        self.prepared = []                  # speech synthesised ahead
        self.near = (True, 'near the task')  # where a start may begin (near_task)
        self.sup = Supervisor(args=_args(**kw), speak=self.speak, spawn=self.spawn,
                              near_task=lambda: self.near,
                              prepare=self.prepared.append,
                              log=lambda _m: None, poses=POSES, poses_file='/p/poses.yaml',
                              joint_positions=lambda _since: self.q,
                              set_pause=self.pauses.append, robot_ready=lambda: self.ready,
                              on_exit=lambda: setattr(self, 'exits', self.exits + 1))

    def speak(self, text, then=None, interrupt=False, started=None):
        self.said.append(text)
        if started:
            self.pending.append(started)
        if then:
            self.pending.append(then)

    def spawn(self, cmd):
        self.procs.append(FakeProc(cmd))
        return self.procs[-1]

    def finish_speech(self):
        while self.pending:
            self.pending.pop(0)()
        self.sup.tick()

    def say(self, text, overlap=False):
        self.sup.handle(parse_commands(text, wake=False), stop_only=overlap)
        self.sup.tick()


def test_start_spawns_at_once_and_announces_meanwhile():
    # 27/11/2026: the launch waited for the announcement's sound, 4 s more on the first start of
    # the session (not synthesised yet); the arm moves ~6 s after the launch anyway
    h = Harness(mode='sim', commander='mpc', control_mode='cbf', human='true')
    h.sup.request_start()
    h.sup.tick()
    assert len(h.procs) == 1 and h.sup.state == 'running'
    assert h.said[-2:] == ['Starting.', 'Simulation, pick and place, MPC, filter, tracking.']
    cmd = h.procs[0].cmd
    assert cmd[:4] == ['ros2', 'launch', 'franka_experiments', 'easy_torque.launch.py']
    # the voice's mode:=sim is the FR3 twin for the franka launch (supervisor.easy_torque_args)
    assert {'commander:=mpc', 'control_mode:=cbf', 'human:=true', 'real:=false', 'simulator:=python'} <= set(cmd)
    assert not any(c.startswith('resume_at_checkpoint') for c in cmd)   # not chosen by voice


def test_shutdown_change_start():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.finish_speech()
    h.say('predictive')                      # while running: kept for the next start
    assert h.procs[0].signals == [] and 'next start' in h.said[-1]
    h.say('Shutdown.')
    assert h.procs[0].signals == [signal.SIGINT] and h.sup.state == 'halting'
    h.say('start')                           # still halting: refused
    assert len(h.procs) == 1
    h.procs[0].code = 0
    h.sup.tick()
    assert h.sup.state == 'idle'
    h.say('filter tracking circle')
    h.say('start')
    h.finish_speech()
    assert len(h.procs) == 2
    assert {'commander:=mpc', 'control_mode:=cbf', 'human:=true',
            'task:=circular'} <= set(h.procs[1].cmd)


def test_stop_during_announcement_cancels():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.say('stop', overlap=True)              # over the announcement: stop still cancels it
    h.finish_speech()
    assert h.procs == [] and h.sup.state == 'idle'


def test_own_voice_only_stops():
    h = Harness(mode='sim')
    h.say('filter start', overlap=True)
    assert h.sup.args['control_mode'] == 'nominal' and h.procs == []


def test_unexpected_exit_and_run_name_suffix():
    h = Harness(mode='sim', run_name='trial')
    h.sup.request_start()
    h.finish_speech()
    assert 'run_name:=trial' in h.procs[0].cmd
    h.procs[0].code = 1
    h.sup.tick()
    assert h.sup.state == 'idle' and h.said[-1] == PHRASES['ended']
    h.say('start')
    h.finish_speech()
    assert 'run_name:=trial_2' in h.procs[1].cmd


def test_segmenter():
    seg = Segmenter(silence_frames=3, min_speech_frames=2, max_frames=50, preroll_frames=2)
    frame = np.ones(512, dtype=np.float32)
    outs = [seg.push(frame * i, voiced, overlap=False) for i, voiced in enumerate(
        [False, False, False, True, True, True, False, False, False])]
    audio, overlap = outs[-1]
    assert all(o is None for o in outs[:-1]) and not overlap
    # 2 pre-roll frames (1, 2) + 3 voiced + 3 silent
    assert len(audio) == 8 * 512 and audio[0] == 1.0
    # a single voiced blip is dropped
    seg2 = Segmenter(silence_frames=2, min_speech_frames=2, preroll_frames=0)
    outs = [seg2.push(frame, v, overlap=True) for v in (True, False, False)]
    assert outs == [None, None, None]


def test_split_argv_keeps_launch_args_away_from_rcl():
    from franka_experiments.voice.supervisor import split_argv
    launch, ros = split_argv(['voice_commander', 'mode:=sim', 'human:=true',
                              '--ros-args', '-p', 'speak:=false'])
    assert launch == ['mode:=sim', 'human:=true']
    assert ros == ['voice_commander', '--ros-args', '-p', 'speak:=false']
    assert split_argv(['voice_commander', 'mode:=sim']) == (['mode:=sim'], ['voice_commander'])


@pytest.mark.parametrize('rate_in', [48000, 44100, 16000])
def test_resampler_streaming_matches_one_shot(rate_in):
    from scipy.signal import resample_poly
    from franka_experiments.voice.audio import Resampler
    t = np.arange(rate_in) / rate_in
    x = (0.5 * np.sin(2 * np.pi * 440 * t) + 0.2 * np.sin(2 * np.pi * 1700 * t)).astype(np.float32)
    r = Resampler(rate_in, 16000)
    block = round(512 * rate_in / 16000)
    y = np.concatenate([r(x[k:k + block]) for k in range(0, len(x), block)])
    ref = resample_poly(np.concatenate([np.zeros(r.pad if rate_in != 16000 else 0), x]),
                        r.up, r.down)[(r.pad * r.up // r.down) if rate_in != 16000 else 0:]
    assert len(y) > 15000
    assert np.max(np.abs(y - ref[:len(y)])) < 1e-4


def _pose_args(cmd):
    return dict(c.split(':=', 1) for c in cmd[4:])


def test_home_from_running_task_halts_first_then_moves():
    h = Harness(mode='real', client_ip='10.0.0.1', controller_ip='10.0.0.2')
    h.sup.request_start()
    h.finish_speech()
    h.say('home')
    assert h.procs[0].signals == [signal.SIGINT] and h.sup.state == 'halting'
    assert len(h.procs) == 1                 # nothing new while the task is going down
    h.procs[0].code = 0
    h.sup.tick()                             # task down → announce the pose
    assert h.sup.state == 'starting' and h.sup.kind == 'pose'
    h.finish_speech()
    # on the driver that is already up: pose_server, no second driver
    assert h.procs[1].cmd == ['ros2', 'run', 'franka_experiments', 'pose_server',
                              '--ros-args', '-p', 'goto:=home', '-p', 'exit_after_goto:=true',
                              '-p', 'poses_file:=/p/poses.yaml']
    h.say('start')                           # still moving: refused, no third launch
    assert len(h.procs) == 2 and h.said[-1] == PHRASES['moving'].format(pose='home')
    h.q = POSES['home']
    h.procs[1].code = 0
    h.sup.tick()
    assert h.sup.state == 'idle' and h.said[-1] == PHRASES['arrived'].format(pose='home')
    h.say('start')
    h.finish_speech()
    assert h.procs[2].cmd[3] == 'easy_torque.launch.py' and 'robot_layer:=none' in h.procs[2].cmd


def test_pause_during_pose_stops_it_and_forgets_nothing_else():
    h = Harness(mode='sim')
    h.say('work')
    h.finish_speech()
    # pose_server also on the twin (it moves the twin's arm as the real one)
    assert h.procs[0].cmd[:4] == ['ros2', 'run', 'franka_experiments', 'pose_server'] and 'goto:=work' in h.procs[0].cmd
    h.say('stop')
    assert h.procs[0].signals == [signal.SIGINT] and h.sup.state == 'halting'
    h.procs[0].code = 0
    h.sup.tick()
    assert h.sup.state == 'idle' and 'Task ended.' not in h.said   # no phrase after the end itself
    assert 'initial_positions' not in h.sup.args


def test_pose_in_sim_then_the_task_on_the_same_robot():
    h = Harness(mode='sim')
    h.say('work')
    h.finish_speech()
    h.q = [v + 0.005 for v in POSES['work']]
    h.procs[0].code = 0
    h.sup.tick()
    assert h.said[-1] == PHRASES['arrived'].format(pose='work')
    h.say('start')
    h.finish_speech()
    cmd = h.procs[1].cmd
    assert 'robot_layer:=none' in cmd and not any(c.startswith('initial_positions') for c in cmd)


def test_end_keeps_the_robot_shutdown_closes_everything():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.finish_speech()
    h.say('end')                             # the task ends, the robot stays up
    assert h.procs[0].signals == [signal.SIGINT] and h.said[-1] == PHRASES['ending']
    h.procs[0].code = 0
    h.sup.tick()
    assert h.sup.state == 'idle' and h.said[-1] == PHRASES['ending'] and h.exits == 0
    h.say('mpc, start')                      # another configuration at once
    h.finish_speech()
    assert len(h.procs) == 2 and 'commander:=mpc' in h.procs[1].cmd
    h.say('shutdown')
    assert h.procs[1].signals == [signal.SIGINT] and h.said[-1] == PHRASES['closing']
    assert h.exits == 0                      # not before the task is down
    h.procs[1].code = 0
    h.sup.tick()
    h.sup.tick()
    assert h.exits == 1                      # once
    h2 = Harness(mode='sim')
    h2.say('shutdown')                       # nothing running: out at once
    h2.sup.tick()
    assert h2.exits == 1 and h2.procs == []


def test_no_start_or_pose_without_the_robot():
    h = Harness(mode='real')
    h.ready = False
    h.say('start')
    h.say('home')
    assert h.procs == [] and h.said[-2:] == [PHRASES['robot_not_ready']] * 2
    h.ready = True
    h.say('start')
    h.finish_speech()
    assert len(h.procs) == 1


def test_signal_group_never_hits_our_own_group():
    import os
    import subprocess as sp
    from franka_experiments.voice.supervisor import signal_group
    child = sp.Popen(['sleep', '30'], start_new_session=True)
    signal_group(child, signal.SIGINT)        # its own session: the group, and we are alive
    assert child.wait(timeout=5) == -signal.SIGINT
    fake = FakeProc(['x'])
    fake.pid = os.getpid()                    # same group as us: only send_signal, no killpg
    signal_group(fake, signal.SIGINT)
    assert fake.signals == [signal.SIGINT]


def test_pose_not_reached_or_unknown():
    h = Harness(mode='sim')
    h.say('home')
    h.finish_speech()
    h.q = POSES['work']
    h.procs[0].code = 0
    h.sup.tick()
    assert h.said[-1] == PHRASES['not_arrived'].format(pose='home')
    assert 'initial_positions' not in h.sup.args
    h.say('home')
    h.finish_speech()
    h.q = None                               # no /joint_states from the pose launch
    h.procs[1].code = 1
    h.sup.tick()
    assert h.said[-1] == PHRASES['pose_ended']


def test_stop_cancels_a_pending_pose():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.finish_speech()
    h.say('home')
    h.say('stop')                            # changed my mind while the task goes down
    h.procs[0].code = 0
    h.sup.tick()                             # stop = the arm still: no pose launch after the halt
    assert h.sup.state == 'idle' and len(h.procs) == 1   # no pose after the stop


def test_pose_during_task_announcement_replaces_it():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.say('work')
    h.finish_speech()                        # the task's callback is stale: only the pose runs
    assert len(h.procs) == 1 and h.procs[0].cmd[3] == 'pose_server' and 'goto:=work' in h.procs[0].cmd


def test_pause_holds_everything_up_and_start_goes_on():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.finish_speech()
    h.say('stop')                            # stop = pause: nothing closes
    assert h.procs[0].signals == [] and h.sup.state == 'running' and h.sup.paused
    assert h.pauses == [True] and h.said[-1] == PHRASES['holding']
    h.say('stop')                            # again: nothing new goes out
    assert h.pauses == [True] and h.said[-1] == PHRASES['still_holding']
    h.say('predictive')                      # "start" now resumes this launch, not a new one
    assert h.said[-1] == 'Set, next start.'
    h.say('start')
    h.finish_speech()
    assert h.pauses == [True, False] and not h.sup.paused and len(h.procs) == 1


def test_pause_over_own_voice_and_stop_while_holding():
    h = Harness(mode='sim')
    h.sup.request_start()
    h.finish_speech()
    h.say('stop', overlap=True)              # gets through the node's voice
    assert h.pauses == [True]
    h.say('shutdown')
    assert h.procs[0].signals == [signal.SIGINT]
    h.procs[0].code = 0
    h.sup.tick()
    assert h.pauses == [True, False] and not h.sup.paused   # the next launch starts free
    h.say('start')
    h.finish_speech()
    assert len(h.procs) == 2 and h.pauses == [True, False]


def test_pause_when_idle_or_announcing():
    h = Harness(mode='sim')
    h.say('stop')
    assert h.said[-1] == PHRASES['idle'] and h.pauses == []
    h.sup.request_start()
    h.say('stop')                            # during the announcement: the start is cancelled
    h.finish_speech()
    assert h.procs == [] and h.sup.state == 'idle' and h.pauses == []


def test_every_phrase_the_code_says_is_in_the_yaml():
    import re
    from pathlib import Path
    from franka_experiments import voice
    from franka_experiments.nodes import voice_commander as vc
    code = Path(vc.__file__).read_text() + ''.join(p.read_text() for p in Path(voice.__file__).parent.glob('*.py'))
    used = set(re.findall(r"PHRASES\['(\w+)'", code))
    used |= set(re.findall(r"'(\w+)' if self\.paused else '(\w+)'", code)[0])
    assert used and used <= set(PHRASES), sorted(used - set(PHRASES))


def test_the_yaml_is_checked(tmp_path):
    import yaml
    from franka_experiments.voice.vocabulary import Vocabulary, vocabulary_path
    raw = yaml.safe_load(open(vocabulary_path(), encoding='utf-8'))
    vocab = Vocabulary.load()
    assert vocab.keywords['tracking'] == ('set', 'human', 'true')        # yaml booleans as text
    assert vocab.negated[('human', 'true')] == 'false' and 'no' in vocab.negations
    assert set(vocab.node) >= {'autostart', 'voice', 'pose_tolerance'}
    for bad in ({'jump': ['fly']}, {'home': ['goto']}, {'fast': ['set', 'speed', 'high']}):
        broken = dict(raw, keywords={**raw['keywords'], **bad})
        path = tmp_path / 'v.yaml'
        path.write_text(yaml.safe_dump(broken))
        with pytest.raises(ValueError):
            Vocabulary.load(str(path))


def test_noise_floor_gate():
    from franka_experiments.voice.audio import FRAME, NoiseFloor, frame_db
    rng = np.random.default_rng(0)
    gate = NoiseFloor(calibration_frames=10, tau_frames=100, min_snr_db=15.0)
    room = lambda amp, n=1: (amp * rng.standard_normal(FRAME * n)).astype(np.float32)  # noqa: E731
    assert gate.passes(room(0.001, 20))[0] is True           # not calibrated: never deaf
    for _ in range(10):
        gate.update(frame_db(room(0.001)))                    # -60 dBFS room
    assert gate.calibrated and gate.floor == pytest.approx(-60.0, abs=0.5)
    near, far = room(0.1, 30), room(0.01, 30)                 # +40 dB / +20 dB / +5 dB
    assert gate.passes(near)[0] and gate.passes(far)[0]
    assert not gate.passes(room(0.0018, 30))[0]
    for _ in range(1000):                                     # the room gets louder: -40 dBFS
        gate.update(frame_db(room(0.01)))
    assert gate.floor == pytest.approx(-40.0, abs=1.0)
    assert gate.passes(near)[0] and not gate.passes(far)[0]
    assert NoiseFloor(10, 100, min_snr_db=0.0).passes(far)[0]  # 0 = off


def test_louder_voice_never_clips():
    from franka_experiments.voice.audio import louder
    t = np.arange(24000) / 24000
    quiet = (0.05 * np.sin(2 * np.pi * 200 * t)).astype(np.float32)
    loud = (0.464 * np.sin(2 * np.pi * 200 * t)).astype(np.float32)     # Kokoro's peaks
    assert np.allclose(louder(quiet, 0.0), quiet)
    gained = louder(quiet, 10.0)
    assert np.abs(gained).max() == pytest.approx(0.05 * 10 ** 0.5, rel=0.03)   # ~linear
    assert np.abs(louder(loud, 10.0)).max() < 1.0


def test_mode_must_be_given():
    from franka_experiments.nodes.voice_commander import main
    with pytest.raises(SystemExit, match='mode:=sim or mode:=real'):
        main(['voice_commander'])                        # never the yaml default (real)
    with pytest.raises(SystemExit):
        main(['voice_commander', 'mode:=hardware'])


def test_fixed_arguments_per_mode():
    from franka_experiments.voice.supervisor import build_launch_args
    sim = build_launch_args(['mode:=sim'])
    assert sim['human_bag'] == '/bags/cbf_final' and sim['mode'] == 'sim'
    assert build_launch_args(['mode:=sim', 'human_bag:=/bags/varied'])['human_bag'] == '/bags/varied'
    assert 'human_bag' not in build_launch_args(['mode:=real'])    # real: the live camera


def test_start_waits_for_every_choice():
    h = Harness(chosen=False, mode='sim')
    h.sup.request_start()
    assert h.sup.state == 'idle' and h.procs == []
    assert h.said[-1] == ('Say pick and place, circle or path, nominal or MPC, filter or no filter, '
                          'tracking or no tracking.')
    h.say('mpc filter')
    h.say('start')
    assert h.said[-1] == 'Say pick and place, circle or path, tracking or no tracking.'
    h.say('circle, no tracking, start')
    h.finish_speech()
    assert h.said[-2:] == ['Starting.', 'Simulation, circle, MPC, filter, no tracking.']
    assert 'Circle.' not in h.said                       # no confirmation before the announcement
    assert {'commander:=mpc', 'control_mode:=cbf', 'task:=circular', 'human:=false'} \
        <= set(h.procs[0].cmd)
    h.say('status')
    assert h.said[-1] == 'Running. Simulation, circle, MPC, filter, no tracking.'


def test_pick_word_sets_pick_and_place():
    assert parse_commands('franka pick and place', wake=True) == [('set', 'task', 'pick_place')]


def test_default_sets_everything_and_says_it():
    h = Harness(chosen=False, mode='sim')
    h.say('default')
    assert h.said[-1] == 'Set.'                          # read aloud only by "franka start"
    assert h.sup.missing() == []
    h.say('default, mpc, start')             # defaults first, the MPC on top, one announcement
    h.finish_speech()
    assert h.said[-2:] == ['Starting.', 'Simulation, pick and place, MPC, no filter, no tracking.']
    assert 'commander:=mpc' in h.procs[0].cmd
    h.say('default')                         # while running: for the next start
    assert h.said[-1] == 'Set, next start.' and h.sup.args['commander'] == 'pick_place'
    assert parse_commands('franka default start', wake=True) == [('defaults',), ('start',)]


def test_startup_checks_report_and_parsers():
    from franka_experiments.voice import startup_checks as sc
    out = ('Device Name                   Serial Number       Firmware Version\n'
           'Intel RealSense D455          213522253979        5.13.0.50\n')
    assert sc.parse_realsense(out) == ['D455 #213522253979']
    # librealsense on this PC, 25/11/2026: no "Intel" in front
    assert sc.parse_realsense('Device Name    Serial Number    Firmware Version\n'
                              'RealSense D455                318122301442        5.13.0.55\n'
                              ) == ['D455 #318122301442']
    assert sc.parse_realsense('No device detected. Is it plugged in?') == []
    assert sc.check_poses({'home': [0] * 6}, ['home', 'work']).status == sc.FAIL
    text = sc.report([sc.Check('camera', sc.FAIL, 'no RealSense'),
                      sc.Check('microphone', sc.OK, 'default')], 'real')
    assert '[FAIL] camera' in text and '[ OK ] microphone' in text and 'NOT READY: camera' in text
    assert 'all OK' in sc.report([sc.Check('bag', sc.OK, 'cbf_kuka')], 'sim')
    assert sc.check_network('203.0.113.77').status in (sc.FAIL, sc.WARN)   # not on this PC


def test_run_line():
    import time
    from franka_experiments.voice.terminal import run_line
    now = time.monotonic()
    topics = {'phase': (now - 30, 'MOVE_TO_PICK'), 'cycle': (now - 30, 2),
              'clock': (now, [5.2, 0.98, 0.0031]), 'cbf': (now, [12, 0.0, 0.0, 0, 0.4123])}
    assert run_line(42.3, topics, False) == ('  42 s | cycle 3 MOVE_TO_PICK | clock 0.98 | '
                                              'err 3 mm | cbf d_min 0.41 m')
    mpc = dict(topics, human=(now, 0.623), mpc=(now, (True, False, 3.7)))
    assert run_line(1, mpc, False).endswith('human 0.62 m | cbf d_min 0.41 m | mpc 3.7 ms')
    mpc['mpc'] = (now, (True, True, 3.7))
    assert run_line(1, mpc, False).endswith('mpc FALLBACK')
    topics['cbf'] = (now - 5, topics['cbf'][1])                 # CBF silent: left out
    assert 'd_min' not in run_line(1, topics, True) and run_line(1, topics, True).endswith('HELD')
    assert run_line(0.4, {}, False) == '   0 s'


def test_voice_terminal_lines():
    import io
    from franka_experiments.voice.terminal import VoiceTerminal
    out = io.StringIO()
    t = VoiceTerminal(out)
    t.robot('Ready.')
    t.you('that looks good', 'no wake word: ignored')
    t.command('commander = mpc')
    t.info('loading')
    assert out.getvalue().splitlines() == [
        'ROBOT:   Ready.', 'YOU:     that looks good   (no wake word: ignored)',
        'COMMAND: commander = mpc', 'voice_commander: loading']


def test_pose_after_the_halt_does_not_cut_the_phrase_before():
    h = Harness(mode='sim')
    h.interrupts = []
    speak = h.speak
    h.sup.speak = lambda text, then=None, interrupt=False, started=None: (
        h.interrupts.append((text, interrupt)), speak(text, then, interrupt, started))
    h.sup.request_start()
    h.finish_speech()
    h.say('home')                            # the operator: may cut what the node was saying
    h.procs[0].code = 0
    h.sup.tick()                             # the node going on by itself: waits its turn
    assert h.interrupts[-2] == (PHRASES['goto_after_halt'].format(pose='home'), True)
    assert h.interrupts[-1][0].endswith(PHRASES['going'].format(pose='home'))
    assert h.interrupts[-1][1] is False


def test_start_announcement_prepared_ahead_and_launch_at_once():
    h = Harness(chosen=False, mode='sim')
    h.say('mpc filter')
    assert h.prepared == []                  # not all chosen yet: nothing to prepare
    h.say('circle no tracking')
    assert h.prepared[-1] == 'Simulation, circle, MPC, filter, no tracking.'
    h.say('start')
    assert h.said[-1] == h.prepared[-1]      # the very phrase prepared: no synthesis wait
    assert len(h.procs) == 1                 # and the launch without waiting for its sound


def test_several_settings_one_confirmation():
    h = Harness(chosen=False, mode='real')
    h.say('pick and place mpc')
    h.say('pick and place mpc no filter tracking')     # two already set, two new
    assert h.said == ['Set.', 'Set.']                   # one "Set." per utterance
    h.say('filter')
    assert h.said[-1] == 'Set.'
    h.sup.request_start()                               # the announcement reads them all
    assert h.said[-2:] == ['Starting.', 'Real robot, pick and place, MPC, filter, tracking.']
    h.finish_speech()
    h.say('nominal no tracking')                        # while running: for the next start
    assert h.said[-1] == 'Set, next start.'

@pytest.mark.parametrize('text, expected', [
    # what Whisper wrote for "franka" on the robot, 25/11/2026
    ('Franca, good work.', [('goto', 'work')]),
    ('Frank start', [('start',)]),
    ('Franca, stop.', [('pause',)]),
    ('franka end', [('end',)]),
    # "cook" alone is a word, not the wake word
    ('I will cook, then go home', []),
    ('cool start', []),
])
def test_wake_word_by_sound(text, expected):
    assert parse_commands(text, wake=True) == expected


def test_trim_silence():
    import numpy as np
    from franka_experiments.voice.audio import trim_silence
    rate = 24_000
    voice = 0.3 * np.sin(np.linspace(0, 400 * np.pi, rate // 2)).astype(np.float32)
    quiet = np.zeros(rate * 4 // 10, dtype=np.float32)
    audio = np.concatenate([quiet, voice, quiet])
    out = trim_silence(audio, rate)
    assert abs(len(out) - (len(voice) + 0.03 * rate + 0.08 * rate)) <= rate // 100
    assert np.abs(out).max() == np.abs(voice).max()
    assert len(trim_silence(np.zeros(10, np.float32), rate)) == 10      # too short: as is


def test_startup_phrases():
    from franka_experiments.voice.vocabulary import startup_phrases
    texts = startup_phrases(_args(mode='real'), POSES)
    assert texts[0] == 'Real robot, ready.'
    # the answers that must come at once right after (9/12/2026): the start and a KUKA stop
    assert texts[1:5] == [PHRASES['starting'], PHRASES['robot_halted'], PHRASES['robot_reconnecting'],
                          PHRASES['robot_ready']]
    assert PHRASES['set'] in texts
    assert 'Going to work.' in texts and 'Going to home.' in texts and 'At home.' in texts
    assert not [t for t in texts if '{' in t]
    assert len(texts) == len(set(texts)) < 128                  # all in the speakers' cache


# ---- hand guiding: "franka collab" ... "franka resume" -------------------------------------------

def _mode_cmd(mode):
    return ['ros2', 'run', 'franka_experiments', 'robot_mode', '--ros-args',
            '-p', f'mode:={mode}']


@pytest.mark.parametrize('text, expected', [
    ('Franka, collab.', [('collab',)]),
    ('franka co lab', [('collab',)]),                      # written apart
    ('Franka, collaboration.', [('collab',)]),
    ('Franka, resume.', [('resume',)]),
    ('franka mpc, resume', [('set', 'commander', 'mpc'), ('resume',)]),   # set first
])
def test_collab_and_resume_words(text, expected):
    assert parse_commands(text, wake=True) == expected


def _goto_of(cmd):
    """The pose of a pose_server command line (-p goto:=<pose>)."""
    assert cmd[:4] == ['ros2', 'run', 'franka_experiments', 'pose_server'], cmd
    return next(c.split(':=', 1)[1] for c in cmd if c.startswith('goto:='))


def _real():
    return Harness(mode='real', client_ip='10.0.0.1', controller_ip='10.0.0.2')


def _finish(h, proc, q=None, code=0):
    if q is not None:
        h.q = q
    proc.code = code
    h.sup.tick()


def test_collab_ends_the_task_then_frees_the_arm_where_it_is():
    h = _real()
    h.say('mpc')
    h.sup.request_start()
    h.finish_speech()
    task = h.procs[0]
    h.say('collab')
    assert task.signals == [signal.SIGINT] and h.sup.state == 'halting'
    assert h.said[-1] == PHRASES['collab_after_halt'] and len(h.procs) == 1
    _finish(h, task)
    h.sup.tick()                             # no pose: straight to torque mode
    assert h.procs[1].cmd == _mode_cmd('hand_guiding') and h.sup.kind == 'mode'
    _finish(h, h.procs[1])
    assert h.sup.robot_mode == 'hand_guiding' and h.sup.state == 'idle'
    assert h.said[-1] == PHRASES['free'] and len(h.procs) == 2
    h.say('collab')
    assert h.said[-1] == PHRASES['already_free'] and len(h.procs) == 2


def test_collab_when_idle_switches_at_once_and_silently_until_free():
    h = _real()
    h.say('collab')
    h.sup.tick()
    assert h.procs[0].cmd == _mode_cmd('hand_guiding') and h.said == []
    _finish(h, h.procs[0])
    assert h.said == [PHRASES['free']]


def test_resume_from_where_the_arm_is_when_near():
    h = _real()
    h.say('mpc filter')
    h.sup.robot_mode = 'hand_guiding'        # after "collab"
    h.say('resume')
    assert h.said[-1] == PHRASES['resume']
    assert h.procs[0].cmd == _mode_cmd('position')   # out of hand guiding first, silently
    _finish(h, h.procs[0])
    assert h.sup.robot_mode == 'position'
    assert h.sup.state == 'starting' and h.said[-2] == PHRASES['starting']  # no work
    h.finish_speech()
    task = h.procs[1].cmd
    assert task[3] == 'easy_torque.launch.py' and 'robot_layer:=none' in task
    assert 'commander:=mpc' in task and 'control_mode:=cbf' in task


def test_resume_far_from_the_task_goes_to_work_first():
    h = _real()
    h.say('mpc filter')
    h.sup.robot_mode = 'hand_guiding'
    h.near = (False, 'TCP 40 cm from the task start')
    h.say('resume')
    _finish(h, h.procs[0])
    h.finish_speech()                                 # the move starts with its phrase
    assert h.said[-1] == PHRASES['via_work'] and _goto_of(h.procs[1].cmd) == 'work'
    _finish(h, h.procs[1], q=POSES['work'])           # at work: no second check
    assert h.sup.state == 'starting' and h.said[-2] == PHRASES['starting']
    h.finish_speech()
    assert h.procs[2].cmd[3] == 'easy_torque.launch.py'
    h.near = (False, 'far')                           # a plain start, far: work first too
    h.say('end')
    _finish(h, h.procs[2])
    h.say('start')
    h.finish_speech()
    assert h.said[-1] == PHRASES['via_work'] and _goto_of(h.procs[3].cmd) == 'work'


def test_start_in_hand_guiding_switches_then_starts_and_resume_after_a_pause_goes_on():
    h = _real()
    h.sup.robot_mode = 'hand_guiding'
    h.say('start')
    assert h.procs[0].cmd == _mode_cmd('position')
    _finish(h, h.procs[0])
    assert h.sup.state == 'starting' and h.said[-2] == PHRASES['starting']
    h2 = _real()
    h2.sup.request_start()
    h2.finish_speech()
    h2.say('stop')
    h2.say('resume')
    assert h2.pauses == [True, False] and len(h2.procs) == 1 and h2.said[-1] == PHRASES['resuming']


def test_resume_needs_the_configuration_and_the_robot():
    h = Harness(chosen=False, mode='real')
    h.sup.robot_mode = 'hand_guiding'
    h.say('resume')
    assert h.procs == [] and h.said[-1].startswith('Say ')
    h = _real()
    h.ready = False
    h.say('resume')
    h.say('collab')
    assert h.procs == [] and h.said[-2:] == [PHRASES['robot_not_ready']] * 2


def test_stop_in_hand_guiding_holds_the_arm_in_position():
    for word in ('stop', 'end'):
        h = _real()
        h.sup.robot_mode = 'hand_guiding'
        h.say(word)
        assert h.procs[0].cmd == _mode_cmd('position') and h.said[-1] == PHRASES['holding']
        _finish(h, h.procs[0])
        assert h.sup.robot_mode == 'position' and h.sup.state == 'idle'
        assert h.said[-1] == PHRASES['holding']   # nothing more said


def test_stop_during_the_switch_to_hand_guiding_comes_back():
    h = _real()
    h.say('collab')
    h.sup.tick()
    switch = h.procs[0]
    h.say('stop')                            # never cut halfway: no signal
    assert switch.signals == [] and h.said[-1] == PHRASES['wait_switch']
    _finish(h, switch)
    h.sup.tick()
    assert h.procs[1].cmd == _mode_cmd('position') and h.said[-1] == PHRASES['holding']
    assert PHRASES['free'] not in h.said
    _finish(h, h.procs[1])
    assert h.sup.robot_mode == 'position' and len(h.procs) == 2


def test_a_pose_in_hand_guiding_switches_first():
    h = _real()
    h.sup.robot_mode = 'hand_guiding'
    h.say('home')
    assert h.procs[0].cmd == _mode_cmd('position')
    assert h.said[-1] == _sentence_going('home')     # said with the switch
    _finish(h, h.procs[0])
    h.sup.tick()
    assert _goto_of(h.procs[1].cmd) == 'home'
    _finish(h, h.procs[1], q=POSES['home'])
    assert h.said[-1] == PHRASES['arrived'].format(pose='home')


def _sentence_going(pose):
    text = PHRASES['going'].format(pose=pose)
    return text[:1].upper() + text[1:]


def test_collab_failures():
    h = _real()
    h.say('collab')
    h.sup.tick()
    _finish(h, h.procs[0], code=2)                   # torque mode failed, back in position
    assert h.sup.robot_mode == 'position' and h.said[-1] == PHRASES['collab_failed']
    h.say('collab')
    h.sup.tick()
    _finish(h, h.procs[1], code=1)                   # unknown: the next move asks again
    assert h.said[-1] == PHRASES['mode_failed'] and h.sup.robot_mode != 'position'
    h.say('work')
    assert h.procs[2].cmd == _mode_cmd('position')


def test_collab_in_simulation_and_shutdown_while_free():
    h = Harness(mode='sim')
    h.say('collab')
    h.sup.tick()
    assert h.procs[0].cmd == ['sim-mode', 'hand_guiding']
    _finish(h, h.procs[0])
    assert h.sup.robot_mode == 'hand_guiding' and h.said[-1] == PHRASES['free']
    h.say('shutdown')                         # the driver going down holds it: no switch first
    h.sup.tick()
    assert len(h.procs) == 1 and h.exits == 1


def test_collab_while_going_to_a_pose_and_during_a_halt():
    h = _real()
    h.say('work')
    h.finish_speech()
    h.say('collab')                           # the pose move is ended first
    assert h.procs[0].signals == [signal.SIGINT]
    _finish(h, h.procs[0])
    h.sup.tick()
    assert h.procs[1].cmd == _mode_cmd('hand_guiding')
    h = _real()
    h.sup.request_start()
    h.finish_speech()
    h.say('end')
    h.say('collab')                           # while the task goes down: after it
    assert h.said[-1] == PHRASES['collab_pending']
    _finish(h, h.procs[0])
    h.sup.tick()
    assert h.procs[1].cmd == _mode_cmd('hand_guiding')


# ---- false stops of 26/11/2026: Whisper writing its prompt back -------------------------------

def test_the_prompt_holds_no_command_and_its_echo_is_dropped():
    from franka_experiments.voice.vocabulary import VOCAB, prompt_echo
    prompt = VOCAB.node['asr_prompt']
    assert prompt and 'franka' in prompt.lower()              # it is there to spell Franka
    for wake in (False, True):
        assert parse_commands(prompt, wake=wake) == [], prompt
        assert parse_commands(prompt + ' ' + prompt, wake=wake) == []
    assert prompt_echo(prompt, prompt) and prompt_echo('Franka.', prompt)
    assert prompt_echo('the robot arm, franka', prompt)
    assert not prompt_echo('Franka, stop.', prompt) and not prompt_echo('Franka collab.', prompt)
    # the old prompt's echo, as heard 11 times on 26/11/2026
    old = 'Franka, stop. Franka, pause. Franka, MPC, filter, tracking.'
    assert prompt_echo('Franka, pause. Franka, pause.', old)


def test_pause_is_not_a_word_any_more():
    for text in ('Franka, pause.', 'Franka, pause. Franka, pause.', 'franka paused', 'franka pose'):
        assert parse_commands(text, wake=True) == [], text
    assert parse_commands('Franka, stop.', wake=True) == [('pause',)]


def test_short_commands_pass_at_a_lower_logprob():
    """26/11/2026 robot session: what Whisper wrote and its logprob."""
    from franka_experiments.voice.vocabulary import asr_sure, short_command
    lo, short = -0.55, -0.85
    for text, logprob in (('Franka collab.', -0.58), ('Franka collab.', -0.63), ('Franka collab', -0.65),
                          ('Franka, Cola.', -0.69), ('Franka cbf circle', -0.82)):
        assert short_command(text), text
        assert asr_sure(text, logprob, lo, short), text
        assert parse_commands(text, wake=True), text
    for text, logprob in (("So if I do now I do this then I say Franka collab.", -0.78),
                          ("Franka, you've done a launch file that goes continuously.", -0.7),
                          ('Franka collab.', -0.9)):
        assert not asr_sure(text, logprob, lo, short), text
    assert asr_sure('anything at all', -0.3, lo, short)


def test_what_whisper_wrote_for_kuka_collab_27_11():
    from franka_experiments.voice.vocabulary import asr_sure, short_command
    for text, logprob in (('Franka pollado.', -0.71), ("Franka con l'admine.", -0.80),
                          ('This is Franka Collab.', -0.80), ("Franka con l'altro.", -0.84)):
        assert parse_commands(text, wake=True) == [('collab',)], text
        assert short_command(text) and asr_sure(text, logprob, -0.55, -0.85), text
    # without the wake word before it: nothing
    assert parse_commands("Io lo faccio con l'altro.", wake=True) == []


@pytest.mark.parametrize('text, snr, phrases, expected', [
    # 27/11/2026, said right after the node's short reply: the operator's
    ('Franka start.', 16, ['Set.'], True),
    ('Set. Franka start.', 13, ['Set.'], True),
    ('Franka go work.', 20, ['At home.'], True),
    ('Franka default', 17, ['At work.'], True),
    # the node's voice back (6-12 dB), even when Whisper put the wake word in
    ('Franka status', 9, ['Running. Real robot, circle, MPC, no filter, tracking.'], False),
    ('Too far, I am going to work first.', 13, ['Too far, going to work first.'], False),
    ('Franka start.', 16, ['Real robot, franka start.'], False),   # its own words: never
])
def test_operator_over_voice(text, snr, phrases, expected):
    from franka_experiments.voice.vocabulary import operator_over_voice
    assert operator_over_voice(text, snr, 12.0, phrases) is expected
    assert operator_over_voice(text, None, 12.0, phrases) is False   # no level: not trusted


# ---- taught path: "franka mark", "franka forget", "franka path" (3/12/2026) ------------------------

@pytest.mark.parametrize('text, expected', [
    ('Franka, mark.', [('mark',)]),
    ('franka marc', [('mark',)]),
    ('Franka, forget.', [('forget',)]),
    ('franka path, resume', [('set', 'task', 'taught'), ('resume',)]),
    ('franka no path', [('set', 'task', 'pick_place')]),
])
def test_taught_path_commands(text, expected):
    assert parse_commands(text) == expected


def test_mark_and_forget_only_when_nothing_runs():
    h = Harness(mode='sim')
    marked, forgotten = [], []
    h.sup.mark_point = lambda: (marked.append(1) or ('point_marked', len(marked)))
    h.sup.forget_points = lambda: forgotten.append(1)
    h.say('franka mark')
    h.say('franka mark')
    assert h.said[-2:] == ['Point 1.', 'Point 2.']
    h.say('franka forget')
    assert forgotten == [1] and h.said[-1] == PHRASES['points_forgotten']
    h.sup.request_start()
    h.finish_speech()
    h.say('franka mark')                       # the task runs: the arm is not where it was put
    assert len(marked) == 2 and h.said[-1] == PHRASES['point_busy']


def test_mark_says_why_a_point_is_refused():
    h = Harness(mode='sim')
    h.sup.mark_point = lambda: ('point_low', 2)
    h.say('franka mark')
    assert h.said[-1] == PHRASES['point_low']


def test_taught_path_needs_three_points_to_start():
    h = Harness(mode='sim', task='taught')
    h.sup.taught_points = lambda: 2
    h.sup.request_start()
    h.sup.tick()
    assert h.procs == [] and h.said[-1] == 'Mark at least 3 points.'
    h.sup.taught_points = lambda: 3
    h.sup.request_start()
    h.sup.tick()
    assert len(h.procs) == 1 and 'task:=taught' in h.procs[0].cmd
    assert h.said[-1].startswith('Simulation, taught path')


def test_a_path_the_commander_would_refuse_is_not_started():
    h = Harness(mode='sim', task='taught')
    h.sup.taught_points = lambda: 4
    h.sup.taught_problem = lambda: 'path_refused'
    h.sup.request_start()
    h.sup.tick()
    assert h.procs == [] and h.said[-1] == PHRASES['path_refused']
