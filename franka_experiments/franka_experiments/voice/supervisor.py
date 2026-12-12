"""The supervisor of the voice commander: the easy_torque launch, the pose moves and the control-mode switches
as child processes, driven by the commands (a state machine, no ROS)."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from franka_experiments.voice.vocabulary import (
    PHRASES, TAUGHT_MIN_POINTS, VOCAB, VOICE_KEYS, _OVERLAP_ACTIONS, _sentence, announcement, missing_phrase)


def parse_launch_args(argv: List[str]) -> Dict[str, str]:
    """`name:=value` arguments for the launch (VOICE_KEYS lower-case; none filled in: they are
    chosen by voice)."""
    args: Dict[str, str] = {}
    for item in argv:
        if ':=' not in item:
            raise ValueError(f"'{item}': launch arguments are name:=value "
                             '(node parameters go after --ros-args)')
        key, value = item.split(':=', 1)
        args[key.strip()] = value.strip()
    for key in VOICE_KEYS:
        if key in args:
            args[key] = args[key].lower()
    return args


def easy_torque_args(args: Dict[str, str]) -> Dict[str, str]:
    """The voice's arguments as franka_experiments' easy_torque.launch.py takes them: its `mode` (sim | real |
    mock, as in kuka-thales) becomes real / simulator / use_fake_hardware (sim = the FR3 twin, simulator:=python;
    mock = the real launch on franka's fake hardware), everything else passed as is."""
    out = {k: v for k, v in args.items() if k != 'mode'}
    mode = args.get('mode', '')
    if mode == 'sim':
        out.setdefault('real', 'false')
        out.setdefault('simulator', 'python')
    elif mode == 'real':
        out.setdefault('real', 'true')
    elif mode == 'mock':
        out.setdefault('real', 'true')
        out.setdefault('use_fake_hardware', 'true')
    return out


def signal_group(proc, sig):
    """sig to the child's whole process group: the launches run in a session of their own, and
    ros2 launch, sent a SIGINT alone, assumes a terminal Ctrl-C already reached its nodes and only
    escalates 5 s later (kuka-thales 25/11/2026: the arm moved on for 5 s, the driver went off after 16 s).
    Never our own group; a child without one (tests, the simulated pose move) gets it directly."""
    try:
        pgid = os.getpgid(proc.pid)
        if pgid != os.getpgrp():
            os.killpg(pgid, sig)
            return
    except (ProcessLookupError, AttributeError, TypeError, PermissionError):
        pass
    try:
        proc.send_signal(sig)
    except (ProcessLookupError, AttributeError):
        pass


@dataclass
class Supervisor:
    """State machine idle → starting (announcement) → running → halting → idle.

    The robot (driver or simulator) is up for the whole session, started by the node
    (robot_layer:=only); what starts and runs here is `kind`: 'task' (easy_torque.launch.py
    robot_layer:=none), 'pose' (pose_server on the running driver; in simulation the simulator
    restarted at the pose) or 'mode' (robot_mode: the FR3's controller, `robot_mode` 'position' or
    'hand_guiding'; nothing to switch in simulation). Steps queued in `_next` run one after the
    other, each once the one before has ended well: a pose asked while the task runs ends it
    first, "collab" is [task ended,] hand guiding, "resume" is [position,] [work,] start (a
    start goes to work first when the arm is too far from the task, near_task).
    "end" ends the task, the robot stays up; "shutdown" ends it and then calls on_exit (the node
    takes the robot down and exits). robot_ready() gates start, the poses and the switches.

    `speak(text, then)` queues text for the speakers and calls `then` once it has been played;
    `spawn(argv)` starts the launch and returns a Popen-like object; `joint_positions(since)`
    returns the latest joint states received after monotonic time `since` (fr3_joint1..7) or None.
    handle() runs in the ASR thread, tick() in the node's thread (spawning happens there only).
    """

    args: Dict[str, str]
    speak: Callable[..., None]
    spawn: Callable[[List[str]], object]
    log: Callable[[str], None] = print              # COMMAND lines
    debug: Callable[[str], None] = lambda _m: None   # details, ROS log file only
    launch: Tuple[str, str] = ('franka_experiments', 'easy_torque.launch.py')
    poses_file: str = ''
    poses: Dict[str, List[float]] = field(default_factory=dict)
    robot_ready: Callable[[], bool] = lambda: True
    connect_robot: Callable[[], None] = lambda: None
    on_exit: Callable[[], None] = lambda: None
    prepare: Callable[[str], None] = lambda _text: None   # speech synthesised ahead
    exiting: bool = False
    _exit_called: bool = False
    joint_positions: Callable[[float], Optional[List[float]]] = lambda _since: None
    # can the task start from where the arm is? (near, why); else it goes to work first
    near_task: Callable[[], Tuple[bool, str]] = lambda: (True, 'not checked')
    set_pause: Callable[[bool], None] = lambda _paused: None
    # Taught path (task:=taught, utils/taught_path.py): mark_point() stores the TCP where the arm
    # is and returns (phrase key, number of points); forget_points() deletes them;
    # taught_points() counts them
    mark_point: Callable[[], Tuple[str, int]] = lambda: ('point_failed', 0)
    forget_points: Callable[[], None] = lambda: None
    taught_points: Callable[[], int] = lambda: 0
    # None, or the phrase key of why the commander would refuse the path (it holds the arm then)
    taught_problem: Callable[[], Optional[str]] = lambda: None
    pose_tolerance: float = 0.02      # [rad] max joint error to call a pose reached
    halt_timeout: float = 30.0
    state: str = 'idle'
    kind: str = 'task'
    goal: Optional[str] = None
    proc: object = None
    paused: bool = False
    runs: int = 0
    robot_mode: str = 'position'      # 'position' | 'hand_guiding' (or unknown after a failure)
    # steps after the current launch: ('goto', pose[, phrase]), ('mode', target[, phrase]),
    # ('start',). phrase '' = silent (said with the step before)
    _next: List[Tuple[str, ...]] = field(default_factory=list)
    _spawn_t: float = 0.0
    _start_token: int = 0
    _spawn_token: Optional[int] = None
    _halt_t0: float = 0.0
    _escalated: bool = False
    _lock: threading.RLock = field(default_factory=threading.RLock)
    perception_layer: bool = False   # camera, tracker, distances, windows kept up by the node

    def command_line(self) -> List[str]:
        args = dict(self.args)
        if 'run_name' in args and self.runs > 1:
            args['run_name'] = f"{args['run_name']}_{self.runs}"
        args['robot_layer'] = 'none'        # the node keeps the robot up
        if self.perception_layer:
            args['perception_layer'] = 'none'   # ... and the perception
        return ['ros2', 'launch', *self.launch,
                *[f'{k}:={v}' for k, v in easy_torque_args(args).items() if v != '']]

    def _real(self) -> bool:
        return self.args.get('mode', '') in ('real', 'hardware')

    def pose_command_line(self, name: str) -> List[str]:
        """The move to a named pose on the robot that is already up: pose_server (a joint-space quintic as q̈ on
        /NS_1/qddot_safe, through qddot_to_torque and rt_torque_controller, then it exits). The same on the
        FR3 twin (it moves its arm like the real one): no simulator restart as on the KUKA."""
        return ['ros2', 'run', 'franka_experiments', 'pose_server', '--ros-args',
                '-p', f'goto:={name}', '-p', 'exit_after_goto:=true',
                '-p', f'poses_file:={self.poses_file}']

    def _on_driver(self) -> bool:
        return self.args.get('mode') in ('real', 'hardware', 'mock')

    def mode_command_line(self, target: str) -> List[str]:
        """The FR3's control mode on the running driver: robot_mode (rt_torque_controller <-> the gravity
        compensation controller for hand guiding; it exits once switched). The twin has no hand to guide it:
        ['sim-mode', target], done at once."""
        if not self._on_driver():
            return ['sim-mode', target]
        return ['ros2', 'run', 'franka_experiments', 'robot_mode', '--ros-args',
                '-p', f'mode:={target}']

    def handle(self, commands, stop_only: bool = False):
        with self._lock:
            # "mpc filter, start": the announcement says the settings, no confirmation each;
            # "pick and place mpc no filter tracking": one confirmation for all of them (one
            # phrase each took 11 s on the robot, 25/11/2026)
            quiet = any(cmd[0] == 'start' for cmd in commands)
            settings = [cmd for cmd in commands if cmd[0] in ('set', 'defaults')]
            batch = len(settings) > 1 and not quiet and not stop_only
            touched: List[str] = []
            for cmd in commands:
                if stop_only and cmd[0] not in _OVERLAP_ACTIONS:
                    continue
                if cmd[0] == 'set':
                    self._set(*cmd[1:], quiet=quiet, silent=batch)
                    touched.append(cmd[1])
                elif cmd[0] == 'defaults':
                    self._defaults(quiet=quiet, silent=batch)
                    touched.extend(VOCAB.voice_keys)
                else:
                    getattr(self, '_' + cmd[0])(*cmd[1:])
            if batch:
                self._say_settings(touched)

    def _say_settings(self, keys=None):
        """"Set." for settings said (several at once: one); the "franka start" announcement reads
        them. While a task runs they wait for the next start, and the phrase says so."""
        running = self.state in ('running', 'starting', 'halting')
        self.speak(PHRASES['set_next_start' if running else 'set'])

    def request_start(self):
        with self._lock:
            self._start()

    def _end(self, quiet=False, hold=True):
        """End the task (Ctrl-C to its process group: soft stop), the robot stays up. In hand
        guiding (hold): the arm held where it is, in position control."""
        self._next = []
        if self.state == 'running' and self.kind == 'mode':
            self._after_switch_hold(quiet)
        elif self.state == 'running':
            self._signal(signal.SIGINT)
            self.state, self._halt_t0, self._escalated = 'halting', time.monotonic(), False
            self.log(f"end: Ctrl-C to the {'pose move' if self.kind == 'pose' else 'task'} "
                     '(the robot stays up)')
            if not quiet:
                self.speak(PHRASES['ending'], interrupt=True)
        elif self.state == 'starting':
            self.state, self._spawn_token = 'idle', None
            if not quiet:
                self.speak(PHRASES['cancelled'], interrupt=True)
        elif self.state == 'idle' and hold and self.robot_mode != 'position':
            self._switch('position', '' if quiet else PHRASES['holding'])
        elif self.state == 'idle' and not quiet:
            self.speak(PHRASES['idle'])

    def _after_switch_hold(self, quiet=False):
        """Stop or end during a control-mode switch: never cut halfway (robot_manager is in the
        middle of it); after it, nothing, or back to position if it was going to hand guiding."""
        if self.goal == 'hand_guiding':
            self._next = [('mode', 'position', PHRASES['holding'])]
        self.log('stop: after the control-mode switch, '
                 + ('back to position control' if self._next else 'nothing more'))
        if not quiet:
            self.speak(PHRASES['wait_switch'], interrupt=True)

    def _shutdown(self):
        """End the task, then everything: the node takes the robot down and exits (in hand
        guiding too: the driver going down closes the brakes)."""
        self.exiting = True
        self.log('shutdown: the task, then the robot, then voice control')
        self.speak(PHRASES['closing'], interrupt=True)
        self._end(quiet=True, hold=False)
        self._next = []

    def _connect(self):
        """The robot again after it went down (an FR3 reflex, the driver's error)."""
        if self.robot_ready():
            self.speak(PHRASES['robot_ready'])
            return
        self.log('connect: starting the robot again')
        self.speak(PHRASES['connecting'])
        # a new driver starts in position control, a driver left up keeps its mode: robot_mode
        # checks before the next move
        self.robot_mode = 'unknown'
        self.connect_robot()

    def _mark(self):
        """"franka mark": the TCP where the arm is, as the next point of the taught path (in hand
        guiding, or held anywhere; never while something runs: the arm must be where the
        operator put it)."""
        if self.state != 'idle':
            self.speak(PHRASES['point_busy'])
            return
        key, count = self.mark_point()
        self.log(f'mark: {key} ({count} points)')
        self.speak(PHRASES[key].format(n=count))

    def _forget(self):
        """"franka forget": the taught points deleted (a new path is marked from the first)."""
        if self.state != 'idle':
            self.speak(PHRASES['point_busy'])
            return
        self.forget_points()
        self.log('forget: taught points deleted')
        self.speak(PHRASES['points_forgotten'])

    def _pause(self):
        """Hold the arm with everything up (qddot_to_velocity at zero, task clock stopped)."""
        if self.state == 'running' and self.kind == 'task':
            if self.paused:
                self.speak(PHRASES['still_holding'])
                return
            self.paused = True
            self.set_pause(True)
            self.log('pause: robot held (/robot_pause true)')
            self.speak(PHRASES['holding'], interrupt=True)
        elif self.state == 'halting':
            self._next = []                  # the arm stays still: nothing after the halt
            self.speak(PHRASES['wait'])
        else:
            # a pose move cannot hold (its trajectory runs to the end): end it; an announced
            # start is cancelled; hand guiding: held in position control; idle says so
            self._end()

    def start_phrase(self) -> str:
        """The announcement said after "Starting." (9/12/2026, the user: the answer to start must come almost at once,
        else one cannot tell it was heard): "Starting." is synthesised at startup and played at once, this one depends
        on the settings and may still be in synthesis (Kokoro 1.7-2.5 s for it, up to 4.7 s heard on the robot)."""
        return announcement(self.args)

    def _prepare_start(self):
        if not self.missing():
            self.prepare(self.start_phrase())

    def missing(self) -> List[str]:
        """Launch arguments not chosen yet (no defaults: they are said by voice)."""
        return [key for key in VOCAB.voice_keys if not self.args.get(key)]

    def _start(self, checked=False):
        """checked: the arm was just brought to work for this start (no check again)."""
        if self.state == 'running' and self.kind == 'task' and self.paused:
            self.paused = False
            self.set_pause(False)
            self.log('resume (/robot_pause false)')
            self.speak(PHRASES['resuming'])
            return
        if self.state == 'idle' and self.missing():
            self._next = []
            self.speak(missing_phrase(self.missing()))
            return
        if self.state == 'idle' and not self.robot_ready():
            self._next = []
            self.speak(PHRASES['robot_not_ready'])
            return
        if self.state == 'idle' and self.args.get('task') == 'taught' \
                and self.taught_points() < TAUGHT_MIN_POINTS:
            self._next = []
            self.speak(PHRASES['need_points'].format(n=TAUGHT_MIN_POINTS))
            return
        if self.state == 'idle' and self.args.get('task') == 'taught':
            problem = self.taught_problem()
            if problem is not None:
                self._next = []
                self.log(f'start: taught path refused ({problem})')
                self.speak(PHRASES[problem])
                return
        if self.state == 'idle' and self.robot_mode != 'position':
            # out of hand guiding first (silently: the start's own phrase follows), then this
            # start again
            self._next = [('start',)] + self._next
            self._switch('position', '')
            return
        if self.state == 'idle' and not checked:
            # the task starts from the arm (its own rise, under the safety filter) when it is near
            # enough; else work first (27/11/2026: after hand guiding the arm can be anywhere)
            near, why = self.near_task()
            self.log(f"start: {why}: {'the task from here' if near else 'work first'}")
            if not near:
                self._next = [('start', 'checked')] + self._next
                self._goto('work', follow_up=True, phrase=PHRASES['via_work'])
                return
        if self.state == 'idle':
            self.state, self.kind, self.goal = 'starting', 'task', None
            self._start_token += 1
            token = self._start_token
            self.debug(f'start, {self.args}')
            # the launch starts at once, the announcement meanwhile: the arm moves no earlier than
            # ~6 s later (camera + tracker, the distance gate's 1 s, the commanders' warm-up), the
            # announcement is over by then. It used to wait for the phrase's sound: 4 s more when
            # it was not synthesised yet (27/11/2026, the first start of the session)
            self._spawn_token = token
            self.speak(PHRASES['starting'])
            self.speak(self.start_phrase())
        elif self.state == 'halting':
            self.speak(PHRASES['wait'])
        elif self.kind == 'pose':
            self.speak(PHRASES['moving'].format(pose=self.goal))
        elif self.kind == 'mode':
            self.speak(PHRASES['wait_switch'])
        else:
            self.speak(PHRASES['busy'])

    def _goto(self, name, follow_up=False, phrase=None):
        """follow_up: a step of a sequence (after a halt, "collab", "resume"), not said by the
        operator: the phrase waits for the one before ("Halting, then home." heard whole) and the
        steps after it stay. phrase: instead of "Going to <pose>." ('' = none)."""
        if not follow_up:
            self._next = []                  # the operator's latest word wins
        if name not in self.poses:
            self._next = []
            self.speak(PHRASES['no_pose'].format(pose=name))
            return
        if not self.args.get('mode'):
            self._next = []
            self.speak(PHRASES['no_mode'])
            return
        if self.pose_command_line(name)[0] != 'sim-pose' and not self.robot_ready():
            self._next = []
            self.speak(PHRASES['robot_not_ready'])
            return
        if self.state == 'starting':
            self.state, self._spawn_token = 'idle', None      # drop the announced start
        if phrase is None:
            phrase = _sentence(PHRASES['going'].format(pose=name))
        if self.state == 'idle' and self.robot_mode != 'position':
            # out of hand guiding first: a pose is a position move. The phrase goes with the switch
            self._next = [('goto', name, '')] + self._next
            self._switch('position', phrase)
        elif self.state == 'idle':
            self.state, self.kind, self.goal = 'starting', 'pose', name
            self._start_token += 1
            token = self._start_token
            self.debug(f'go to {name}')
            if not phrase:
                self._spawn_token = token    # said with the step before: move at once
                return
            # the move starts with the phrase's sound: pose_server needs ~1.5 s before the arm
            # moves, "Going to work." is over by then (it used to wait for the end: ~4 s in all)
            self.speak(phrase, started=lambda: self._announced(token), interrupt=not follow_up)
        elif self.state == 'running' and self.kind == 'pose' and self.goal == name:
            self.speak(PHRASES['goto_same'].format(pose=name))
        elif self.state == 'running' and self.kind != 'mode':
            self._signal(signal.SIGINT)
            self.state, self._halt_t0, self._escalated = 'halting', time.monotonic(), False
            self._next = [('goto', name)]
            self.log(f'{name}: Ctrl-C to the task first, then the move')
            self.speak(PHRASES['goto_after_halt'].format(pose=name), interrupt=True)
        else:   # halting, or a control-mode switch (never cut halfway)
            self._next = [('goto', name)]
            self.speak(PHRASES['goto_pending'].format(pose=name))

    def _switch(self, target, phrase=''):
        """The FR3's control mode to target ('position' | 'hand_guiding'), from idle: robot_mode on
        the driver, at once (the phrase, if any, is said meanwhile)."""
        if self._on_driver() and not self.robot_ready():
            self._next = []
            self.speak(PHRASES['robot_not_ready'])
            return
        self.state, self.kind, self.goal = 'starting', 'mode', target
        self._start_token += 1
        self._spawn_token = self._start_token
        self.debug(f'control mode {target}')
        if phrase:
            self.speak(phrase, interrupt=True)

    def _run_steps(self, steps, phrase, phrase_after_halt, phrase_pending):
        """steps one after the other: at once from idle (an announced start dropped), after the
        halt of a running task or pose (Ctrl-C), after a control-mode switch (never cut)."""
        if self.state == 'starting':
            self.state, self._spawn_token = 'idle', None
        self._next = list(steps)
        if self.state == 'idle':
            if phrase:
                self.speak(phrase, interrupt=True)
            self._continue()
        elif self.state == 'running' and self.kind != 'mode':
            self._signal(signal.SIGINT)
            self.state, self._halt_t0, self._escalated = 'halting', time.monotonic(), False
            self.log(f"Ctrl-C to the {'pose move' if self.kind == 'pose' else 'task'} first, "
                     f'then {[s[:2] for s in steps]}')
            self.speak(phrase_after_halt, interrupt=True)
        else:
            self.speak(phrase_pending)

    def _continue(self):
        """The next queued step."""
        step, self._next = self._next[0], self._next[1:]
        self.debug(f'next step {step}, then {self._next}')
        if step[0] == 'goto':
            self._goto(step[1], follow_up=True, phrase=step[2] if len(step) > 2 else None)
        elif step[0] == 'mode':
            self._switch(step[1], step[2] if len(step) > 2 else '')
        elif step[0] == 'start':
            self._start(checked=len(step) > 1)

    def _collab(self):
        """Hand guiding where the arm is: the task ends (soft stop), then the gravity compensation controller
        with the hand_guiding_controller. "resume" (or "start") goes back to the task, from work."""
        switching = self.state == 'running' and self.kind == 'mode'
        if (self.robot_mode == 'hand_guiding' and self.state == 'idle') or (
                switching and self.goal == 'hand_guiding'):
            self._next = []
            self.speak(PHRASES['already_free'])
            return
        if self._on_driver() and not self.robot_ready():
            self.speak(PHRASES['robot_not_ready'])
            return
        self.log('collab: ' + ('end the task, then ' if self.state == 'running' else '')
                 + 'hand guiding where the arm is')
        # the switch takes ~0.7 s on the robot: "Free to move" once it is done says it all
        self._run_steps([('mode', 'hand_guiding')], '',
                        PHRASES['collab_after_halt'], PHRASES['collab_pending'])

    def _resume(self):
        """Back to the task with the configuration it had: position control (out of hand
        guiding), then the task from where the arm is if it is near enough, else from work
        (see _start). After a pause it goes on, as "start"."""
        if self.state == 'running' and self.kind == 'task':
            if self.paused:
                self._start()
            else:
                self.speak(PHRASES['busy'])
            return
        if self.missing():
            self.speak(missing_phrase(self.missing()))
            return
        if self._on_driver() and not self.robot_ready():
            self.speak(PHRASES['robot_not_ready'])
            return
        self.log('resume: ' + ('position control, ' if self.robot_mode != 'position' else '')
                 + 'then the task')
        self._run_steps([('start',)], PHRASES['resume'], PHRASES['resume'], PHRASES['resume'])

    def _announced(self, token):
        with self._lock:
            if self.state == 'starting' and token == self._start_token:
                self._spawn_token = token

    def _status(self):
        if self.state == 'running' and self.kind == 'pose':
            self.speak(_sentence(PHRASES['going'].format(pose=self.goal)))
            return
        if self.state == 'running' and self.kind == 'mode':
            self.speak(PHRASES['wait_switch'])
            return
        idle = PHRASES['status_free'] if self.robot_mode == 'hand_guiding' else PHRASES['idle']
        state = {'idle': idle, 'starting': '',
                 'running': PHRASES['status_holding' if self.paused else 'status_running'],
                 'halting': PHRASES['status_halting']}[self.state]
        missing = missing_phrase(self.missing()) if self.missing() else ''
        self.speak(' '.join(p for p in (state, announcement(self.args), missing) if p))

    def _defaults(self, quiet=False, silent=False):
        """Every launch argument chosen by voice to the yaml's default, said aloud."""
        if not VOCAB.defaults:
            return
        for key, value in VOCAB.defaults.items():
            self.args[key] = value
        self.log('defaults: ' + ', '.join(f'{k} = {v}' for k, v in VOCAB.defaults.items()))
        self._prepare_start()
        if silent or (quiet and self.state == 'idle'):
            return
        self._say_settings()

    def _set(self, key, value, quiet=False, silent=False):
        """silent: part of several settings said at once, confirmed together (_say_settings)."""
        if self.args.get(key) == value:
            if not quiet and not silent:
                self._say_settings()
            return
        self.args[key] = value
        self.log(f'{key} = {value}')
        self._prepare_start()
        if silent or (quiet and self.state == 'idle'):
            return
        self._say_settings()

    def _signal(self, sig):
        if self.proc is not None:
            signal_group(self.proc, sig)

    def tick(self):
        """Spawn after the announcement, notice the launch's exit, escalate a stuck halt."""
        with self._lock:
            if self.state == 'starting' and self._spawn_token == self._start_token:
                self._spawn_token = None
                if self.kind == 'pose':
                    cmd = self.pose_command_line(self.goal)
                elif self.kind == 'mode':
                    cmd = self.mode_command_line(self.goal)
                else:
                    self.runs += 1
                    cmd = self.command_line()
                self.debug(' '.join(cmd))
                if self.kind == 'pose':
                    self.log(f'move to {self.goal}: ' + (
                        'the simulator restarted at the pose' if cmd[0] == 'sim-pose'
                        else 'pose_server on the running driver'))
                elif self.kind == 'mode':
                    self.log(f'control mode {self.goal}: ' + (
                        'nothing to switch in simulation' if cmd[0] == 'sim-mode'
                        else 'robot_mode on the running driver'))
                else:
                    self.log('launch easy_torque: ' + ' '.join(
                        f'{k}={self.args[k]}' for k in ['mode', *VOCAB.voice_keys] if self.args.get(k)))
                self._spawn_t = time.monotonic()
                self.proc = self.spawn(cmd)
                self.state = 'running'
            if self.proc is not None and self.proc.poll() is not None:
                code = self.proc.poll()
                what = {'pose': 'pose move', 'mode': 'control-mode switch'}.get(self.kind, 'task')
                self.log(f'{what} ended (exit {code})')
                self.proc = None
                halted = self.state == 'halting'
                self.state = 'idle'
                if self.paused:      # the next launch must not start held
                    self.paused = False
                    self.set_pause(False)
                ok = True            # the steps after it go on
                if self.kind == 'mode':
                    ok = self._mode_done(self.goal, code, last=not self._next)
                elif self.kind == 'pose' and not halted:
                    ok = self._pose_done(self.goal, quiet=bool(self._next))
                elif not self.exiting and not halted and not self._next:
                    # ended by itself (an error): say it; after "end" the operator heard
                    # "Ending the task." already (the exit comes 1-2 s later: too late to say)
                    self.speak(PHRASES['ended'])
                if self._next and ok and not self.exiting:
                    self._continue()
                else:
                    self._next = []
            elif (self.state == 'halting' and not self._escalated
                  and time.monotonic() - self._halt_t0 > self.halt_timeout):
                # launch escalates by itself; this is for a launch that ignores the SIGINT
                self.log(f'launch still up {self.halt_timeout:g} s after the shutdown: SIGTERM')
                self._signal(signal.SIGTERM)
                self._escalated = True
            if self.exiting and self.state == 'idle' and not self._exit_called:
                self._exit_called = True
                self.on_exit()

    def _pose_done(self, name, quiet=False) -> bool:
        """The pose move ended by itself: say whether the arm is at the pose (quiet: only if not,
        a step follows). True if it is."""
        q = self.joint_positions(self._spawn_t)
        if q is None:
            self.speak(PHRASES['pose_ended'])
            return False
        error = float(np.max(np.abs(np.asarray(q, dtype=float) - self.poses[name])))
        self.log(f"{name} {'reached' if error <= self.pose_tolerance else 'NOT reached'} "
                 f'({error:.3f} rad from it)')
        if error > self.pose_tolerance:
            self.speak(PHRASES['not_arrived'].format(pose=name))
            return False
        if not quiet:
            self.speak(PHRASES['arrived'].format(pose=name))
        return True

    def _mode_done(self, target, code, last=True) -> bool:
        """robot_mode ended (0: in target; 2: hand guiding failed, back in position; else
        unknown). The arm free is said once it is (last step); a failure always."""
        if code == 0:
            self.robot_mode = target
            if last and target == 'hand_guiding':
                self.speak(PHRASES['free'], interrupt=True)
            return True
        # unknown → not 'position': the next move asks robot_mode again (it checks first)
        self.robot_mode = 'position' if code == 2 else 'unknown'
        self.log(f'control mode {target} FAILED (exit {code}): robot in {self.robot_mode} '
                 '(log: experiment_logs/voice/*_mode.log)')
        self.speak(PHRASES['collab_failed' if code == 2 else 'mode_failed'], interrupt=True)
        return False

    def shutdown(self, timeout: float, ctrl_c: bool):
        """The node is going down: Ctrl-C to the task's process group and wait for it (it runs
        in a session of its own: a terminal Ctrl-C reached only this node)."""
        with self._lock:
            proc, self.state, self._next = self.proc, 'halting', []
        if proc is None or proc.poll() is not None:
            return
        self._signal(signal.SIGINT)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            self.log('launch still up: SIGTERM')
            self._signal(signal.SIGTERM)
            try:
                proc.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                self._signal(signal.SIGKILL)


class DoneProc:
    """A launch that is over at once with exit 0, Popen-like (the control-mode switch in
    simulation: the simulators have no torque mode, the arm stays where it is)."""

    pid = None

    def poll(self):
        return 0

    def send_signal(self, _sig):
        pass

    def wait(self, timeout=None):
        return 0


class SimPoseMove:
    """A named pose in simulation, Popen-like for the Supervisor: the simulator has no way to move
    the arm by itself, so the robot layer is restarted at the pose (restart(q) -> bool, in a thread)."""

    pid = None

    def __init__(self, restart: Callable[[List[float]], bool], q: List[float]):
        self.code: Optional[int] = None
        self._thread = threading.Thread(target=lambda: setattr(
            self, 'code', 0 if restart(q) else 1), name='voice_sim_pose', daemon=True)
        self._thread.start()

    def poll(self):
        return self.code

    def send_signal(self, _sig):
        pass                                  # a restart is over in a couple of seconds

    def wait(self, timeout=None):
        self._thread.join(timeout)
        if self.code is None:
            raise subprocess.TimeoutExpired('sim-pose', timeout)
        return self.code


def load_poses(path: str = '') -> Dict[str, List[float]]:
    """Named joint poses of config/poses.yaml (the ones pose_server knows)."""
    import yaml
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('franka_experiments'),
                            'config', 'poses.yaml')
    with open(path, encoding='utf-8') as fh:
        poses = yaml.safe_load(fh)['poses']
    return {name: [float(v) for v in values] for name, values in poses.items()}


def split_argv(argv: List[str]) -> Tuple[List[str], List[str]]:
    """(launch arguments, argv for rclpy). Split by hand: rcl takes a `name:=value` before
    --ros-args for a (deprecated) remap rule and remove_ros_args drops it, so `mode:=sim` would
    vanish and the launch would start with launch_defaults.yaml's mode (real)."""
    if '--ros-args' in argv:
        i = argv.index('--ros-args')
        return argv[1:i], argv[:1] + argv[i:]
    return argv[1:], argv[:1]


def build_launch_args(launch_argv: List[str]) -> Dict[str, str]:
    """The command line's name:=value, the mode required, the yaml's fixed arguments of that
    mode under them."""
    launch_args = parse_launch_args(launch_argv)
    mode = launch_args.get('mode')
    if mode not in ('sim', 'real', 'mock', 'gazebo'):
        # never launch_defaults.yaml's mode (real): the operator says which robot moves
        sys.exit('voice_commander: pass mode:=sim or mode:=real (./scripts/voice.sh sim|real)')
    for key, value in VOCAB.fixed.get(mode, {}).items():
        launch_args.setdefault(key, value)
    return launch_args
