"""Voice commander — microphone, speech recognition and speakers in one node, driving easy_torque.

The three audio nodes of the HRAI project (course-project-of-hrai-25-26-spacebots,
exchange/src/tiago/nodes) in one process:

  microphone  Silero VAD on 32 ms frames → one utterance per pause. HRAI read /audio_stamped from
              audio_capture; here the frames come straight from PortAudio (sounddevice), so no
              audio_common package and no temporary .wav files
  asr         faster-whisper (large-v3-turbo on the GPU, the keywords as hotwords) on the utterance, in
              memory; asr_backend: moonshine is the CPU alternative
  speakers    Kokoro TTS played with sounddevice (what HRAI's speakers node did on /audio_reply,
              here also on /voice/say)

and a supervisor. At startup the node brings the robot up and keeps it up for the whole session
(`easy_torque.launch.py robot_layer:=only`: franka_bringup with rt_torque_controller, or the
simulator), checks it with everything else (a table on the terminal), says the result, and then
starts tasks on it (`robot_layer:=none`) as the operator says:

  stop         /robot_pause true: the task clock ramps to zero (the reference stops where it is) and the
               commander / MPC hold the arm there; every node and the robot stay up. "start" goes on
               from there (/robot_pause false). During a pose move it ends the move. ("pause" is
               no command since 26/11/2026: Whisper wrote it back from its prompt, see the yaml)
  end          Ctrl-C to the task's process group: its nodes brake and close; the robot layer
               (rt_torque_controller holding the arm) stays up, another configuration can start at once
  shutdown     end, then Ctrl-C to the robot layer (franka_bringup or the twin),
               then this node exits
  connect      after an FR3 stop: its error recovery, else the robot layer again
  home, work   end the task if it runs, then the named pose of config/poses.yaml on the running
               robot: pose_server (a joint-space quintic through qddot_to_torque and rt_torque_controller;
               NO safety filter and no human tracking while it moves), the same on the twin.
               "start" runs the task from there
  collab       hand guiding where the arm is: end the task if it runs (soft stop), then the FR3's
               gravity compensation controller (robot_mode node): the arm is moved by hand and
               stays where it is left. "stop"/"end" hold it there (rt_torque_controller again)
  resume       back to the task: position control, then the task with the configuration it
               had, from where the arm is when it is near the task (base within 11 deg, TCP
               within 22 cm of the task start, tool within 30 deg: utils/task_start.py), else
               from work ("start" does the same; after a pause it goes on, as "start")
  nominal, mpc commander:=pick_place | mpc
  filter       control_mode:=cbf           ("no filter"   → control_mode:=nominal)
  circle       task:=circular              ("no circle"   → task:=pick_place)
  tracking     human:=true                 ("no tracking" → human:=false)
  path         task:=taught: the points marked in hand guiding ("franka collab", "franka mark" at each point,
               3 or more, then "franka path, resume"); "forget" drops them
  default      every launch argument back to its default (task, commander, control_mode, human)
  start        after a pause: go on; after a stop or a pose: launch again with the new
               configuration
  status       repeat the state and the configuration

Every command needs the wake word first ("kuka, mpc filter, start"); see the yaml for aliases.
The arguments are fixed when the launch starts, so a mode change takes effect at the next start:
say "end", the modes, then "start". Words said while the robot is running are kept for the next
start; the robot never restarts on its own.

While the node speaks, the microphone also hears the speakers: those utterances are only checked
for stop, end and shutdown (none of the node's phrases contains them), and only when Whisper is
sure of them, so the operator can stop the robot over the node's voice. An utterance made only of
the words of Whisper's prompt is its echo (Whisper writes the prompt back on unclear sound) and
is dropped. Voice is NOT a safety function: the enabling switch and the E-stop stay in hand.

    ./scripts/voice.sh sim | real        (from the host: the container, the domain, the node)
    ros2 run franka_experiments voice_commander mode:=sim [commander:=mpc ...] \\
        [--ros-args -p autostart:=true]

Keywords, phrases, the launch arguments the voice changes and this node's parameter defaults are in
config/voice_commander.yaml.

Every `name:=value` argument goes to easy_torque.launch.py; this node's own parameters go after
--ros-args. Ctrl-C in the terminal stops the launch as before (same process group) and this node
waits for it to exit.

Topics: /voice/transcription (String, every utterance), /voice/active (Bool, VAD),
/voice/state (String, the launch arguments and the state), /voice/say (String, text to speak),
/robot_pause (Bool, latched, published),
/voice/command (String, handled as if heard:
    ros2 topic pub --once /voice/command std_msgs/msg/String "{data: stop}").

Dependencies (docker/Dockerfile): torch, faster-whisper, transformers, kokoro, silero-vad, sounddevice, and the
host's PulseAudio socket in the container (docker-compose.yml).
"""

import json
import os
import re
import sys
import time
from typing import Dict

import rclpy
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from franka_experiments.utils.config import parse_cpus
from franka_experiments.voice import startup_checks as sc
from franka_experiments.voice.arm_checks import ArmChecks
from franka_experiments.voice.listener import Listener
from franka_experiments.voice.robot_layer import RobotLayer
from franka_experiments.voice.run_monitor import RunMonitor
from franka_experiments.voice.speakers import Speakers
from franka_experiments.voice.supervisor import DoneProc, SimPoseMove, Supervisor, build_launch_args, load_poses, split_argv
from franka_experiments.voice.terminal import TERM
from franka_experiments.voice.vocabulary import (
    VOCAB, _OVERLAP_ACTIONS, _UNSURE_ACTIONS, operator_over_voice, parse_commands, prompt_echo, ready_phrase,
    startup_phrases, wake_split)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class VoiceCommander(Node):
    def __init__(self, launch_args: Dict[str, str]):
        super().__init__('voice_commander')
        # defaults: the node section of config/voice_commander.yaml (comments there)
        p = {name: self.declare_parameter(name, default).value for name, default in VOCAB.node.items()}
        self.p = p
        self.pub_text = self.create_publisher(String, '/voice/transcription', 10)
        self.pub_active = self.create_publisher(Bool, '/voice/active', 10)
        self.pub_state = self.create_publisher(String, '/voice/state', 10)
        # pause: qddot_to_velocity holds the arm, the task clock stops (latched: a node that starts later still
        # gets it; false at startup)
        self.pub_pause = self.create_publisher(Bool, '/robot_pause', LATCHED)
        self.pub_pause.publish(Bool(data=False))
        self.create_subscription(String, '/voice/say', lambda m: self.say(m.data), 10)
        # text handled as if heard (tests, or the keyboard when the room is too loud)
        self.create_subscription(String, '/voice/command', lambda m: self._on_text(m.data, False), 10)
        self._exit_requested = False
        self.launch_args = launch_args
        self.arm = ArmChecks(p, lambda: self.robot.js, lambda: self.supervisor.args)
        self.robot = RobotLayer(self, p, launch_args, self.say, self._spawn, self.arm, lambda: self._exit_requested)
        # the FR3's 1 kHz joint states (the twin's 500 Hz): best effort, the latest only
        self.create_subscription(JointState, '/NS_1/franka/joint_states', self.robot.on_joint_states,
                                 qos_profile_sensor_data)
        log = self.get_logger()
        poses = load_poses(p['poses_file'])
        poses_path = p['poses_file'] or os.path.join(
            get_package_share_directory('franka_experiments'), 'config', 'poses.yaml')

        # The robot first (driver + activation, or the simulator): up for the whole session, it comes up while
        # the models load; the startup checks wait for its joint states. 27/11/2026 (the user): camera, tracker,
        # distances and the debugging windows up for the whole session too (perception_layer)
        self.robot.start()
        if p['perception_layer']:
            self.robot.start_perception()

        import torch
        torch.set_num_threads(int(p['torch_threads']))
        try:
            torch.set_num_interop_threads(1)
        except RuntimeError:
            pass
        # robot, camera, bag, files: checked in threads while the models load
        from concurrent.futures import ThreadPoolExecutor
        checks_pool = ThreadPoolExecutor(max_workers=4)
        pending_checks = [checks_pool.submit(job) for job in sc.check_jobs(launch_args, poses, p)]
        pending_checks.append(checks_pool.submit(self.arm.load_task_start, sc))
        log.info('loading Kokoro (TTS), Silero VAD and the ASR...')
        # the models' own warnings (torch dropout/weight_norm, "Device set to use cpu") are not for the
        # operator: the startup checks say what was loaded and where
        import warnings
        warnings.filterwarnings('ignore', category=UserWarning)
        warnings.filterwarnings('ignore', category=FutureWarning)
        try:
            from transformers.utils import logging as hf_logging
            hf_logging.set_verbosity_error()
        except ImportError:
            pass
        TERM.info('loading the voice models...')
        t_load = time.monotonic()
        self.speakers = Speakers(log, p['speak'], p['voice'], p['lang'], float(p['speech_speed']),
                                 p['output_device'], int(p['nice']), gain_db=float(p['output_gain_db']),
                                 echo_tail_s=float(p['echo_tail_s']))
        self.supervisor = Supervisor(
            args=launch_args, speak=self.say, spawn=self._spawn,
            log=lambda m: (TERM.command(m), log.info(m)), debug=log.info,
            launch=(p['launch_package'], p['launch_file']),
            poses_file=poses_path, poses=poses, joint_positions=self.robot.joint_positions,
            near_task=self.arm.near_task, robot_ready=self.robot.ready, connect_robot=self.robot.reconnect,
            prepare=self.speakers.prepare, on_exit=self._request_exit,
            set_pause=lambda paused: self.pub_pause.publish(Bool(data=paused)),
            mark_point=self.arm.mark_point, forget_points=self.arm.forget_points,
            taught_points=self.arm.taught_count, taught_problem=self.arm.taught_problem,
            pose_tolerance=float(p['pose_tolerance']), halt_timeout=float(p['halt_timeout']))
        self.supervisor.perception_layer = self.robot.perception is not None
        t_tts = time.monotonic() - t_load
        # every fixed phrase synthesised now, in the speakers' idle time, so an answer plays at once (Kokoro takes
        # 0.4-1.6 s a phrase depending on the CPU load). "Ready" first: it is said once the checks are done
        for text in startup_phrases(launch_args, poses):
            self.speakers.prepare(text)
        self.listener = Listener(
            log, self._on_text, self._publish_active, self.speakers.speaking,
            device=p['input_device'], vad_threshold=float(p['vad_threshold']),
            silence_ms=float(p['silence_ms']), min_speech_ms=float(p['min_speech_ms']),
            max_utterance_s=float(p['max_utterance_s']), asr_model=p['asr_model'],
            asr_device=p['asr_device'], nice=int(p['nice']),
            noise_calibration_s=float(p['noise_calibration_s']),
            noise_tau_s=float(p['noise_tau_s']), min_snr_db=float(p['min_snr_db']),
            asr_backend=p['asr_backend'], asr_compute_type=p['asr_compute_type'],
            asr_fallback_model=p['asr_fallback_model'], asr_prompt=p['asr_prompt'],
            asr_min_logprob=float(p['asr_min_logprob']),
            asr_min_logprob_short=float(p['asr_min_logprob_short']))
        t_asr = time.monotonic() - t_load - t_tts
        try:
            self.listener.start()
        except Exception as exc:  # noqa: BLE001 - no microphone: say why, then give up
            TERM.block(sc.report([sc.Check('microphone', sc.FAIL, str(exc))], launch_args['mode']))
            raise
        # the room noise first, before the node's own voice is in the room
        log.info(f"[microphone] measuring the room noise for {p['noise_calibration_s']:g} s")
        TERM.info(f"measuring the room noise ({p['noise_calibration_s']:g} s), keep quiet...")
        if not self.listener.calibrated.wait(float(p['noise_calibration_s']) + 10.0):
            log.warning('[microphone] no noise floor yet (someone speaking?): every utterance passes until it '
                        'has one')
        log.info(f"keywords (after '{VOCAB.wake_words[0] if VOCAB.wake_words else ''}'): "
                 + ', '.join(sorted(VOCAB.keywords)) + ' ("no <keyword>" to switch off)')
        checks = [
            sc.Check('text-to-speech', sc.OK if p['speak'] else sc.WARN,
                     f"Kokoro {p['voice']}, +{p['output_gain_db']:g} dB ({t_tts:.1f} s)"
                     if p['speak'] else 'off (speak:=false): phrases only in the log'),
            sc.Check('speech recog.', sc.OK if self.listener.asr.backend == p['asr_backend'] else sc.WARN,
                     f'{self.listener.asr.name} ({t_asr:.1f} s)'),
            sc.Check('microphone', sc.OK, self.listener.mic),
            sc.check_speakers(p),
            sc.Check('room noise', sc.OK, f'{self.listener.noise.floor:.1f} dBFS, gate '
                     f"+{p['min_snr_db']:g} dB") if self.listener.noise.calibrated else
            sc.Check('room noise', sc.WARN, 'not measured (someone speaking?): no gate yet'),
        ] + [c for f in pending_checks for c in (f.result() if isinstance(f.result(), list)
                                                  else [f.result()])] + [self.robot.check(sc)]
        checks_pool.shutdown(wait=False)
        TERM.block(sc.report(checks, launch_args['mode']))
        failed = [c.name for c in checks if c.status == sc.FAIL]
        # "Real robot, ready." (the table on the terminal has the details); a failed check is said instead of
        # "ready": "Real robot, camera not ready."
        self.say(ready_phrase(launch_args, failed))
        if p['autostart']:
            self.supervisor.request_start()
        self._last_state = None
        self.create_timer(0.1, self._tick)
        self.monitor = RunMonitor(self, p, self.supervisor, self.say, self.speakers.speaking, self.robot, self.arm)

    def say(self, text, then=None, interrupt=False, started=None):
        self.speakers.say(text, then=then, interrupt=interrupt, started=started)

    def _spawn(self, cmd, kind=None):
        """The supervisor's and the robot layer's launches: in simulation a pose move is the simulator restarted
        at the pose and a control-mode switch nothing (the simulators have no torque mode)."""
        if cmd[0] == 'sim-pose':
            return SimPoseMove(self.robot.restart_at, self.supervisor.poses[cmd[1]])
        if cmd[0] == 'sim-mode':
            return DoneProc()
        kind = kind or ('pose' if 'pose_server' in cmd else 'mode' if 'robot_mode' in cmd else 'task')
        if kind == 'task':
            self.monitor.run.clear()      # no phase/cycle left over from the previous run
        return self.robot.launch(cmd, kind)

    def _request_exit(self):
        self._exit_requested = True

    @property
    def exit_requested(self):
        return self._exit_requested

    def wait_quiet(self, timeout=6.0):
        """Until the speakers are done (the last phrase heard whole), at most timeout."""
        t_end = time.monotonic() + timeout
        time.sleep(0.3)                   # the phrase queued just before
        while time.monotonic() < t_end and (self.speakers.speaking() or not self.speakers.queue.empty()):
            time.sleep(0.1)

    def _publish_active(self, active):
        """The VAD thread's speech flag; after Ctrl-C the context is gone while the thread ends: dropped."""
        if self.context.ok():
            try:
                self.pub_active.publish(Bool(data=active))
            except Exception:              # rclpy RCLError: the context went down between the check and here
                pass

    def _on_text(self, text, overlap, sure=True, snr=None):
        if prompt_echo(text, self.p['asr_prompt']):
            # Whisper wrote its prompt back (unclear sound): never a command
            self.get_logger().info(f'[voice] prompt echo ignored: "{text}"'
                                   f'{" (over own voice)" if overlap else ""}')
            return
        commands = parse_commands(text)
        if overlap and not sure:
            # over the node's own voice only what Whisper is sure of: 26/11/2026 its voice
            # came back as "Kuka, pause." 13 times and stopped the arm
            if commands:
                self.get_logger().info(f'[voice] unsure over own voice: "{text}" {commands} '
                                       '-> ignored')
            return
        if overlap and commands and operator_over_voice(
                text, snr, float(self.p['overlap_min_snr_db']), list(self.speakers.recent)):
            # the operator's, said over the node's voice or right after it
            self.get_logger().info(f'[voice] over own voice, the operator\'s ({snr:.0f} dB): '
                                   f'"{text}"')
            overlap = False
        if not sure and any(c[0] not in _UNSURE_ACTIONS for c in commands):
            # Whisper unsure (a noise read as the prompt, or a mumble): only a stop goes
            kept = [c for c in commands if c[0] in _UNSURE_ACTIONS]
            self.get_logger().info(f'[voice] unsure of "{text}": {commands} -> {kept}')
            if not kept:
                if not overlap:
                    TERM.you(text, 'not sure of it: say it again')
                return
            commands = kept
        if not overlap and text.strip():
            if commands:
                TERM.you(text)
            else:
                tokens = re.sub(r'[^a-z]+', ' ', text.lower().replace("'", '')).split()
                woke = not VOCAB.wake_required or wake_split(tokens) is not None
                TERM.you(text, f"{'not understood' if woke else 'no wake word'}: ignored")
        if overlap:
            # Heard while the node was speaking: its own voice, ignored without a trace. Only
            # the operator's "franka stop/pause/shutdown" said over it gets through (the phrases
            # never contain the wake word, stop, pause or shutdown:
            # test_no_spoken_phrase_parses_as_stop)
            commands = [c for c in commands if c[0] in _OVERLAP_ACTIONS]
            if not commands:
                return
            TERM.you(text, 'over the robot voice')
        else:
            self.pub_text.publish(String(data=text))
        if commands:
            self.get_logger().info(f'[voice] commands {commands}'
                                   f'{" (over own voice)" if overlap else ""}')
            self.supervisor.handle(commands, stop_only=overlap)

    def _tick(self):
        self.supervisor.tick()
        self.robot.watch()
        sup = self.supervisor
        state = (sup.state, sup.kind, sup.goal, sup.paused, sup.robot_mode, json.dumps(sup.args, sort_keys=True))
        if state != self._last_state:
            self._last_state = state
            self.pub_state.publish(String(data=json.dumps(
                {'state': sup.state, 'kind': sup.kind, 'goal': sup.goal,
                 'paused': sup.paused, 'robot_mode': sup.robot_mode, 'args': sup.args})))

    def close(self, ctrl_c):
        self.supervisor.shutdown(timeout=float(self.p['halt_timeout']), ctrl_c=ctrl_c)
        if self.robot.perception is not None:
            TERM.command('perception: Ctrl-C')
            self.robot.stop_perception()
        TERM.command('robot: Ctrl-C to the robot layer')
        self.robot.stop()
        TERM.command('robot: down')
        self.listener.close()
        self.speakers.close()


def pin_to_perception_cpus(spec: str) -> None:
    """Pin this process (Whisper, the VAD, the TTS) and what it starts to the perception CPUs of easy_torque's CPU
    split; launches that pin their nodes elsewhere override it. '' or CPUs this machine lacks: no pin."""
    try:
        cpus = parse_cpus(spec)
        if cpus and max(cpus) < (os.cpu_count() or 0):
            os.sched_setaffinity(0, cpus)
    except (ValueError, OSError):
        pass


def main(argv=None):
    argv = sys.argv if argv is None else argv
    launch_argv, ros_argv = split_argv(argv)
    launch_args = build_launch_args(launch_argv)
    pin_to_perception_cpus(launch_args.get('perception_cpus', '8-19'))
    if os.environ.get('VOICE_ROS_STDOUT') != '1':
        # the terminal shows the ROBOT/YOU/COMMAND lines; the details stay in the ROS log file
        if '--ros-args' not in ros_argv:
            ros_argv = ros_argv + ['--ros-args']
        i = ros_argv.index('--ros-args') + 1
        ros_argv = ros_argv[:i] + ['--disable-stdout-logs'] + ros_argv[i:]
        TERM.info(f"ROS log in {os.environ.get('ROS_LOG_DIR', '~/.ros/log')}")
    rclpy.init(args=ros_argv)
    node = None
    ctrl_c = False
    try:
        node = VoiceCommander(launch_args)
        while rclpy.ok() and not node.exit_requested:     # "franka shutdown" ends the loop
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.exit_requested:
            node.wait_quiet()                 # "Closing everything." heard whole
    except KeyboardInterrupt:
        ctrl_c = True
    except ExternalShutdownException:
        pass
    finally:
        if node is not None:
            node.close(ctrl_c)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
