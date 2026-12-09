"""Voice commands "hey robot: ..." (10/11/2026): microphone with voice activity detection, speech recognition and speech,
command interpreter, in the ROS domain of the robot: the commands go to handover_manager on /handover/command.
11/11/2026 (KUKA), 1/12 (FR3): voice runs in the franka_ros2 container. Its extra dependencies are the KUKA's .voice_env, mounted in /opt/voce:
torch for Silero VAD and moonshine-voice for Small Streaming. Install the latter and its weights with
`bash /ws/scripts/setup_voice_small.sh`. The microphone and speech nodes get this environment through VOICE_ENV;
the robot nodes never see it. Recognition still consumes completed WAV utterances from voice_microphone.

  ros2 launch franka_thales_experiments voice.launch.py [mic_device:=2] [output_device:=...] [speak:=false] [silence_s:=0.6]
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VOICE_ENV_DIR = os.environ.get('FRANKA_VOICE_ENV', '/opt/voce')   # FR3: the KUKA's .voice_env mounted in the franka_ros2 container
VOICE_ENV = ({'PYTHONPATH': f'{VOICE_ENV_DIR}/site-packages_tts:{VOICE_ENV_DIR}/site-packages_moonshine:{VOICE_ENV_DIR}/site-packages_hf:{VOICE_ENV_DIR}/site-packages:' + os.environ.get('PYTHONPATH', ''),
              'FRANKA_VOICE_ENV': VOICE_ENV_DIR,
              'TORCH_HOME': f'{VOICE_ENV_DIR}/cache/torch', 'HF_HOME': f'{VOICE_ENV_DIR}/cache/huggingface',
              'HF_HUB_OFFLINE': '1', 'OMP_NUM_THREADS': '2'} if os.path.isdir(VOICE_ENV_DIR) else {})


def voice_process(context):
    """Microphone, recognition, speaker and voice_commands: one process (nodes/voice.py), one parameter section per node."""
    import tempfile
    import yaml
    v = lambda name: LaunchConfiguration(name).perform(context)
    on = lambda name: v(name).lower() == 'true'
    sections = {
        'voice_microphone': {'device': v('mic_device'), 'silence_s': float(v('silence_s')), 'min_utterance_dbfs': float(v('min_dbfs'))},
        'voice_recognition': {'model_size': v('model_size'), 'model_path': v('model_path')},
        'voice_speaker': {'speak': on('speak'), 'output_device': v('output_device'), 'output_dir': v('output_dir')},
        'voice_commands': {'use_sim_time': on('sim_clock'),   # 20/11: replays on the bag's clock
                           'stop_without_wake': on('stop_without_wake'), 'gesture_commands': on('gestures'),
                           'pose_server': on('poses'), 'require_wake': on('require_wake'), 'bare_commands': v('asr') != 'whisper'}}
    f = tempfile.NamedTemporaryFile('w', suffix='_voice_params.yaml', delete=False)
    yaml.safe_dump({n: {'ros__parameters': p} for n, p in sections.items()}, f)
    f.close()
    return [Node(package='franka_thales_experiments', executable='voice', output='screen', additional_env=VOICE_ENV,
                 arguments=[] if on('mic') else ['--no-mic'], parameters=[f.name])]


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('mic_device', default_value='', description="input device: index or part of the name ('' the default)"),
        DeclareLaunchArgument('output_device', default_value='', description="output device ('' the default)"),
        DeclareLaunchArgument('mic', default_value='true', description='20/11: false: no microphone node (bag replays)'),
        DeclareLaunchArgument('sim_clock', default_value='false', description='20/11: voice_commands on /clock (a bag replayed slower, lab_voice BAG_RATE)'),
        DeclareLaunchArgument('speak', default_value='true', description='false: the answers are only logged'),
        DeclareLaunchArgument('output_dir', default_value='', description="'' the sound card; a folder: WAV files for a player on the host (lab_voice.sh)"),
        DeclareLaunchArgument('silence_s', default_value='0.6', description='silence that ends an utterance [s]'),
        DeclareLaunchArgument('model_size', default_value='small', description='Moonshine Small Streaming (small)'),
        DeclareLaunchArgument('model_path', default_value=f'{VOICE_ENV_DIR}/models/moonshine-small-streaming',
                             description='Local Small Streaming model directory; no runtime download'),
        DeclareLaunchArgument('stop_without_wake', default_value='true', description='a bare "stop" is obeyed'),
        DeclareLaunchArgument('poses', default_value='false', description='true: "franka, go home | go ready" through pose_server'),
        # 17/11: Whisper large-v3-turbo on the GPU (voice_whisper) recognises; Moonshine (voice_speech) takes over by itself when Whisper is
        # not alive. asr:=moonshine: Moonshine only, as before. min_dbfs: utterances quieter than this (peak) are background, dropped
        DeclareLaunchArgument('asr', default_value='whisper', description='whisper (GPU, Moonshine as fallback) | moonshine'),
        DeclareLaunchArgument('min_dbfs', default_value='-100.0', description='utterance peak under this [dBFS]: background voice, dropped'),
        DeclareLaunchArgument('gestures', default_value='false', description='true: fist of the standby hand = stop, open palm = continue'),
        DeclareLaunchArgument('require_wake', default_value='true', description='false: "grasping" / "following" alone count, without "hey robot"'),
        # 20/11 (a bag replay heard the person in the room through the laptop microphone: "Kuka, I'm going catch you later" became a
        # grasp in the replay of 162429): mic:=false, no microphone at all (the bag's own sentences are replayed)
        ExecuteProcess(cmd=['python3', '-m', 'franka_thales_experiments.nodes.voice_whisper', '--ros-args', '-r', '__node:=voice_whisper'],
                       name='voice_whisper', output='screen', condition=IfCondition(PythonExpression(["'", arg('asr'), "' == 'whisper'"])),
                       # 17/11 lab PC: kuka-thales without torch in the image, the perception stack in KUKA_PERCEPTION_ENV (lab_voice.sh) gives Whisper its torch
                       additional_env={'PYTHONPATH': f'{VOICE_ENV_DIR}/site-packages_hf:' + (os.environ['FRANKA_PERCEPTION_ENV'] + ':' if os.environ.get('FRANKA_PERCEPTION_ENV') else '') + os.environ.get('PYTHONPATH', ''),
                                       'HF_HUB_OFFLINE': '1', 'TRANSFORMERS_NO_TORCHVISION': '1'}),
        OpaqueFunction(function=voice_process),
    ])
