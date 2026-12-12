"""The robot and perception layers of the voice commander: easy_torque robot_layer:=only (franka_bringup with
rt_torque_controller, or the FR3 twin) and perception_layer:=only, up for the whole session; the joint states; why
the FR3 stopped (the robot layer's log: libfranka's reflex, the twin's) and the recovery. From kuka-thales."""

import collections
import os
import signal
import subprocess
import threading
import time

import numpy as np

from franka_experiments.utils.constants import FR3_JOINT_NAMES as JOINT_NAMES
from franka_experiments.voice.supervisor import easy_torque_args, signal_group
from franka_experiments.voice.terminal import TERM
from franka_experiments.voice.vocabulary import PHRASES, VOICE_KEYS


class RobotLayer:
    """node: the VoiceCommander (logger, spin at startup); p: its parameters; launch_args: the session's;
    say(text, ...): the speakers; spawn(cmd, kind): the node's launcher (its launch() for these kinds);
    arm: ArmChecks (forward kinematics of the stop hints); exit_requested(): the node is closing."""

    def __init__(self, node, p, launch_args, say, spawn, arm, exit_requested):
        self.node, self.p, self.launch_args, self.say, self.spawn = node, p, launch_args, say, spawn
        self.arm, self.exit_requested = arm, exit_requested
        self.proc = None                      # the robot layer's process
        self.lock = threading.Lock()
        self.quiet = False                    # a stop or restart of ours: not a loss
        self.lost_said = False
        self.perception = None                # the perception layer's process
        self.perception_lost_said = False
        self.activator_status = ''            # (KUKA's robot_activator: none on the FR3)
        self.stop_reason = None               # the last FR3 stop: {'t', 'key', 'said', 'spoken'}
        # the robot's joint states: robot ready, where a pose move left the arm, and the last ~0.6 s of them
        # for why a stop happened (voice/franka_stop.py)
        self.js = None
        self.js_history = collections.deque(maxlen=160)

    def on_activator(self, msg):
        """(KUKA's robot_activator state; no such node on the FR3: kept for the shared supervisor logic) once per change:
        a stop and its reconnection,
        or the reconnection given up (the controller refuses at once: a joint beyond its
        limit, 27/11/2026)."""
        status, previous = msg.data, self.activator_status
        self.activator_status = status
        if status == previous or self.quiet:
            return
        if status == 'reconnecting':
            TERM.error('robot: the robot stopped, reconnecting')
            self.say_halted()
            # the driver's reason line may come a moment after the event: wait for it
            def say():
                if not self.say_stop_reason(self.stop_reason, True):
                    rec = self.stop_reason
                    fresh_said = rec is not None and rec['said'] and time.monotonic() - rec['t'] < 4.0
                    if not fresh_said:
                        self.say(PHRASES['robot_reconnecting'])
            threading.Timer(0.6, say).start()
        elif status.startswith('failed'):
            TERM.error(f'robot: {status}. Bring the joint back inside its limit (Desk, guiding mode), '
                       'then say "franka connect"')
            self.say(PHRASES['robot_failed'], interrupt=True)
        elif status == 'active' and previous == 'reconnecting':
            self.say(PHRASES['robot_ready'])

    def reconnect(self):
        """"franka connect": after a stop the FR3 waits for an error recovery (franka_msgs ErrorRecovery on the
        real robot, the twin's ~/error_recovery): tried first; if the robot layer is down or the recovery fails,
        the robot layer again, stopped first, in a thread (it takes a few seconds)."""
        def restart():
            proc = self.proc
            if proc is not None and proc.poll() is None and self.error_recovery():
                self.say(PHRASES['robot_ready'])
                return
            if proc is not None and proc.poll() is None:
                self.stop()
            self.activator_status = ''
            self.start()
        threading.Thread(target=restart, name='voice_reconnect', daemon=True).start()

    def error_recovery(self, timeout=10.0):
        """The FR3's error recovery: the twin's std_srvs/Trigger, or franka_msgs/action/ErrorRecovery; True if
        it answered success."""
        ns = '/' + str(self.launch_args.get('namespace', 'NS_1')).strip('/')
        cmd = (['ros2', 'service', 'call', f'{ns}/rt_torque_controller/error_recovery', 'std_srvs/srv/Trigger']
               if self.launch_args.get('mode', 'sim') != 'real' else
               ['ros2', 'action', 'send_goal', f'{ns}/action_server/error_recovery',
                'franka_msgs/action/ErrorRecovery', '{}'])
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
        except (OSError, subprocess.TimeoutExpired):
            return False
        ok = 'success=True' in out or 'SUCCEEDED' in out
        TERM.command(f"error recovery: {'done' if ok else 'failed'}")
        return ok

    def launch(self, cmd, kind):
        """A launch in a session of its own (signal_group stops it whole; a terminal Ctrl-C reaches only the node,
        which then stops it), its output in a file (launch_output: file) so that the terminal keeps the voice
        lines. The robot layer's file is read back for the reason of an FR3 stop."""
        if self.p['launch_output'] != 'file':
            return subprocess.Popen(cmd, start_new_session=True)
        folder = self.p['launch_log_dir'] or os.path.join(
            os.path.dirname(os.environ.get('ROS_LOG_DIR', os.path.expanduser('~/.ros/log'))),
            'voice')
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"{time.strftime('%Y%m%d_%H%M%S')}_{kind}.log")
        out = open(path, 'w')
        out.write(' '.join(cmd) + '\n\n')
        out.flush()
        TERM.command(f'output: tail -f {path}')
        try:
            proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        finally:
            out.close()                   # the child keeps its own descriptor
        if kind == 'robot':
            # libfranka (and the twin) say why the robot stopped on their output: read back from the file
            threading.Thread(target=self.watch_log, args=(path, proc),
                             name='voice_robot_log', daemon=True).start()
        return proc

    def watch_log(self, path, proc):
        """Follows the robot layer's log: the reason of an FR3 stop (voice/franka_stop.py)."""
        from franka_experiments.voice.franka_stop import StopReasonParser
        parser = StopReasonParser()
        try:
            fh = open(path, 'r', errors='replace')
        except OSError:
            return
        with fh:
            while True:
                line = fh.readline()
                if not line:
                    if proc.poll() is not None:
                        return
                    time.sleep(0.05)
                    continue
                found = parser.feed(line)
                if found is not None:
                    self.on_stop_reason(*found)

    def on_stop_reason(self, key, spoken, terminal):
        hint_spoken, hint_terminal = '', ''
        # the joint states before the stop tell a fast arm or a joint at its limit
        if key in ('joint_velocity', 'collision', 'other', 'deviation'):
            try:
                hint_spoken, hint_terminal = self.stop_hint()
            except Exception as exc:  # noqa: BLE001 - only a hint
                self.node.get_logger().warn(f'stop hint: {exc}')
        rec = {'t': time.monotonic(), 'key': key, 'said': False,
               'spoken': spoken + (f', {hint_spoken}' if hint_spoken else '')}
        self.stop_reason = rec
        TERM.error(f'robot: FR3 stop: {terminal}' + (f' -- {hint_terminal}' if hint_terminal else ''))
        self.say_halted()
        # said on its own (the FR3 has no reconnection of its own: "franka connect" recovers)
        threading.Timer(1.5, self.say_stop_reason, args=(rec, False)).start()

    def stop_hint(self):
        from franka_experiments.utils.config import load_franka_joint_limits
        from franka_experiments.voice.franka_stop import motion_hint
        if not hasattr(self, '_limits'):
            self._limits = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
        lim = self._limits
        now = time.monotonic()
        history = [h for h in list(self.js_history) if now - h[0] < 1.0]
        tcp = None
        if self.arm.task_start is not None:
            tcp = lambda q: self.arm.task_start._tcp(np.asarray(q, dtype=float))[0]  # noqa: E731
        return motion_hint(history, lim['q_min'], lim['q_max'], tcp=tcp, qdot_max=lim['qdot_max'])

    def say_halted(self):
        """'Robot halted.' at once, once per stop: synthesised at startup, it is heard while the reason is still
        being synthesised."""
        now = time.monotonic()
        if self.quiet or now - getattr(self, '_halted_said_t', -1e9) < 4.0:
            return
        self._halted_said_t = now
        self.say(PHRASES['robot_halted'], interrupt=True)

    def say_stop_reason(self, rec, reconnecting):
        """'Joint limit, reconnecting.' after 'Robot halted.': once per stop, nothing during our own stops."""
        if rec is None or rec['said'] or self.quiet or time.monotonic() - rec['t'] > 4.0:
            return False
        rec['said'] = True
        key = 'robot_halted_reason' if reconnecting else 'robot_halted_only'
        text = PHRASES[key].format(reason=rec['spoken'])
        self.say(text[:1].upper() + text[1:])
        return True

    # --- the robot layer: easy_torque.launch.py robot_layer:=only, up for the whole session

    def command(self, initial_positions=None):
        args = {'robot_layer': 'only', 'mode': self.launch_args['mode'], 'gui': 'false'}
        for key in ('robot_ip', 'use_fake_hardware', 'namespace', 'twin_params', 'rt_pin_cpu'):
            if self.launch_args.get(key):
                args[key] = self.launch_args[key]
        return ['ros2', 'launch', self.p['launch_package'], self.p['launch_file'],
                *[f'{k}:={v}' for k, v in easy_torque_args(args).items()]]

    def start_perception(self):
        """easy_torque perception_layer:=only: camera (bag in sim), tracker, distances, windows."""
        args = {k: v for k, v in self.launch_args.items() if k not in VOICE_KEYS and k != 'run_name'}
        args.update(robot_layer='none', perception_layer='only')
        cmd = ['ros2', 'launch', self.p['launch_package'], self.p['launch_file'],
               *[f'{k}:={v}' for k, v in easy_torque_args(args).items() if v != '']]
        TERM.command('perception: ' + ' '.join(cmd[4:]))
        self.perception = self.spawn(cmd, kind='perception')

    def stop_perception(self, timeout=10.0):
        proc, self.perception = self.perception, None
        if proc is None or proc.poll() is not None:
            return
        signal_group(proc, signal.SIGINT)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            signal_group(proc, signal.SIGKILL)

    def start(self, initial_positions=None):
        with self.lock:
            if self.proc is not None and self.proc.poll() is None:
                return
            cmd = self.command(initial_positions)
            TERM.command('robot: ' + ' '.join(cmd[4:]))
            self.js = None
            self.proc = self.spawn(cmd, kind='robot')
            self.lost_said = False

    def stop(self, timeout=20.0):
        """Ctrl-C to the robot layer (franka_bringup or the twin)."""
        with self.lock:
            proc, self.proc = self.proc, None
            self.quiet = True
        if proc is None or proc.poll() is not None:
            self.quiet = False
            return
        signal_group(proc, signal.SIGINT)
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            signal_group(proc, signal.SIGTERM)
            try:
                proc.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                signal_group(proc, signal.SIGKILL)
        self.quiet = False

    def restart_at(self, q):
        """Simulation only: the simulator again, at q; True once its joint states are there."""
        self.quiet = True
        self.stop(timeout=10.0)
        self.quiet = True
        self.start(initial_positions=q)
        ok = self.wait(20.0)
        self.quiet = False
        return ok

    def ready(self, max_age=1.0):
        proc, js = self.proc, self.js
        return (proc is not None and proc.poll() is None and js is not None
                and time.monotonic() - js[0] <= max_age)

    def wait(self, timeout, spin=False):
        """spin: at startup, from the constructor, the node is not spinning yet: its own
        spin_once delivers the joint states (later the main loop does, from another thread)."""
        import rclpy
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.ready():
                return True
            if spin:
                rclpy.spin_once(self.node, timeout_sec=0.1)
            else:
                time.sleep(0.1)
        return False

    def check(self, sc):
        timeout = float(self.p['robot_timeout_s'])
        t0 = time.monotonic()
        what = 'FR3 (franka_bringup)' if self.launch_args['mode'] == 'real' else 'FR3 twin'
        if self.wait(timeout, spin=True):
            return sc.Check('robot', sc.OK, f'{what} up, joint states '
                            f'({time.monotonic() - t0:.1f} s more after the models)')
        dead = self.proc is None or self.proc.poll() is not None
        return sc.Check('robot', sc.FAIL, f"{what} {'exited' if dead else 'silent'}: no joint "
                        f'states in {timeout:g} s (log: experiment_logs/voice/*_robot.log); '
                        'say "franka connect" to try again')

    def watch(self):
        """The robot layer ending on its own (the driver's error) is said once."""
        per = self.perception
        if (per is not None and per.poll() is not None and not self.perception_lost_said
                and not self.exit_requested()):
            self.perception_lost_said = True
            TERM.error(f'perception layer ended (exit {per.poll()}): camera, tracker and windows '
                       'are down (log: experiment_logs/voice/*_perception.log)')
        proc = self.proc
        if (proc is not None and proc.poll() is not None and not self.quiet
                and not self.lost_said and not self.exit_requested()):
            self.lost_said = True
            TERM.error(f'robot layer ended (exit {proc.poll()}): say "franka connect"')
            self.say(PHRASES['robot_lost'], interrupt=True)

    def on_joint_states(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(name in pos for name in JOINT_NAMES):
            self.js = (time.monotonic(), [pos[name] for name in JOINT_NAMES])
            self.js_history.append(self.js)

    def joint_positions(self, since):
        js = self.js
        return js[1] if js is not None and js[0] >= since else None
