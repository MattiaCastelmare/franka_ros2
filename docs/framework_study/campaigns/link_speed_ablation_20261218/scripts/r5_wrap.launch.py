"""R5 E2 harness (2026-12-02, SIMULATION ONLY, outside the repository): include the UNMODIFIED
gz_cbf_stack.launch.py after global SetParameter actions taken from the environment variable R5_FILTER_PARAMS
("key=value;key=value"). Used only for cbf_safety_filter parameters that neither set:= nor stage5_set:= expose
(go_around_gain). The filter declares every parameter with the fr3_control.yaml value as default and reads back the
ROS override, so this changes that one run only; no source, launch or config file is touched. Nodes that do not
declare the parameter ignore it. Every other launch argument passes through unchanged (included launch files inherit
the caller's launch configurations).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParameter


def generate_launch_description():
    spec = os.environ.get('R5_FILTER_PARAMS', '')
    acts = []
    for kv in [x for x in spec.split(';') if x.strip()]:
        k, v = kv.split('=', 1)
        acts.append(SetParameter(name=k.strip(), value=yaml.safe_load(v.strip())))
    acts.append(LogInfo(msg=f'[r5_wrap] global filter parameter overrides: {spec!r}'))
    gz = os.path.join(get_package_share_directory('franka_simulation_experiments'), 'launch', 'gz_cbf_stack.launch.py')
    acts.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(gz)))
    return LaunchDescription(acts)
