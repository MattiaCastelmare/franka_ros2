"""voice: microphone, speech recognition (Moonshine), speaker and voice_commands in one process (one executor).

Each node keeps its name and parameters (config/params/<node>.yaml; the launch passes its overrides in one params file).
Whisper (voice_whisper) stays a process of its own: it needs a different Python environment (torch).
  voice [--no-mic] --ros-args --params-file <file>
"""
import sys

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from franka_thales_experiments.utils import quiet_shutdown


def main(args=None):
    argv = list(sys.argv[1:] if args is None else args)
    mic = '--no-mic' not in argv
    argv = [a for a in argv if a != '--no-mic']
    rclpy.init(args=[sys.argv[0]] + argv)
    quiet_shutdown.install()
    from franka_thales_experiments.nodes import voice_commands
    from franka_thales_experiments.nodes.voice_speech import VoiceRecognition, VoiceSpeaker
    nodes = []
    try:
        if mic:
            from franka_thales_experiments.nodes.voice_microphone import VoiceMicrophone
            nodes.append(VoiceMicrophone())
        nodes += [VoiceRecognition(), VoiceSpeaker(), voice_commands.make_node()]
        executor = MultiThreadedExecutor(num_threads=len(nodes) + 2)
        for n in nodes:
            executor.add_node(n)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if quiet_shutdown.still_running():
            raise
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
