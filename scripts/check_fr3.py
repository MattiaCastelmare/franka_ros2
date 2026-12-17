"""Offline checks for franka_voice.sh. No ROS nodes, hardware or controller commands."""
import os
from pathlib import Path
import shlex
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

from franka_msgs.msg import LinkDistance
from franka_thales_experiments.utils.object_detection import YOLO_WEIGHTS
from franka_thales_experiments.utils.voice_parsing import parse


def main():
    for name in ('franka_bringup', 'franka_description', 'franka_gripper', 'realsense2_camera',
                 'franka_experiments', 'franka_thales_msgs', 'franka_rt_controllers'):
        get_package_share_directory(name)
    if not {'track_id', 'range_m'}.issubset(LinkDistance.get_fields_and_field_types()):
        sys.exit('Outdated franka_msgs. Rebuild the message package in /ros2_ws.')
    share = Path(get_package_share_directory('franka_thales_experiments'))
    voice = Path(os.environ['FRANKA_VOICE_ENV'])
    files = [share / 'scripts' / f'grasp_pose_{name}.py' for name in ('base', 'rl', 'prior')]
    files += [share / 'config' / f'{name}_extrinsics.yaml' for name in ('camera', 'd405')]
    files += [Path(YOLO_WEIGHTS), voice / 'models/moonshine-small-streaming/encoder.ort',
              voice / 'cache/torch/hub/snakers4_silero-vad_master/hubconf.py',
              Path(get_package_share_directory('franka_rt_controllers')) / 'config/gripper_controller.yaml']
    files.extend(voice / 'models/moonshine-small-streaming' / name for name in (
        'adapter.ort', 'cross_kv.ort', 'decoder_kv.ort', 'frontend.model.ort',
        'frontend.weights.ort', 'streaming_config.json', 'tokenizer.bin'))
    tracker = Path('/ros2_ws/src/.fr3_assets/rtmlib/hub/checkpoints')
    if not tracker.parent.is_dir():
        tracker = Path.home() / '.cache/rtmlib/hub/checkpoints'
    files.extend(tracker / name for name in (
        'yolox_tiny_8xb8-300e_humanart-6f3252f9.onnx',
        'rtmw-dw-l-m_simcc-cocktail14_270e-256x192_20231122.onnx',
        'rtmpose-m_simcc-hand5_pt-aic-coco_210e-256x256-74fb594_20230320.onnx'))
    if os.environ.get('ASR', 'whisper') == 'whisper':
        model = yaml.safe_load((share / 'config/params/voice_whisper.yaml').read_text())['model_path']
        files += [Path(model) / 'model.safetensors']
    params = dict(arg.split(':=', 1) for arg in shlex.split(os.environ.get('POSE_ARGS', '')) if ':=' in arg)
    root = Path('/ros2_ws/src/franka_experiments/models/rl_grasp')
    files.append(Path(params.get('policy_path', root / 'policy_mm6.pt')))
    evaluator = Path(params.get('gq5_dir', root / 'gq5n2'))
    files.extend(evaluator / f'gq5_{i}.pt' for i in range(3))
    missing = [str(p) for p in files if not p.is_file() or not p.stat().st_size]
    if missing:
        sys.exit('Missing FR3 files:\n' + '\n'.join(missing))
    for text, intent in [('Franka, follow', 'follow'), ('Franka, grasp', 'grasp'), ('Stop', 'stop')]:
        if parse(text, bare_commands=False)[0] != intent:
            sys.exit(f'Voice check failed: {text}')
    if parse('Kuka, follow', awake=True)[0] is not None:
        sys.exit('Voice check failed: wrong robot accepted')
    print(f'FR3 offline checks passed ({len(files)} files, ROS packages, command parser). '
          'Hardware, calibrations and live sensor data have not been verified.')


if __name__ == '__main__':
    main()
