from glob import glob

from setuptools import find_packages, setup

package_name = "franka_thales_experiments"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/params", glob("config/params/*.yaml")),
        ("share/" + package_name + "/config/params/profiles", glob("config/params/profiles/*.yaml")),
        ("share/" + package_name + "/scripts", glob("scripts/*.py")),
        # the FR3 URDF (with the Franka Hand), for containers without franka_description
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf") + glob("urdf/*.yaml")),
        # FR3 RL grasp policy and evaluator (models/rl_grasp, 4/11/2026; ~4 MB)
        ("share/" + package_name + "/models/rl_grasp", glob("models/rl_grasp/*.pt")),
        ("share/" + package_name + "/models/rl_grasp/gq5d", glob("models/rl_grasp/gq5d/*.pt")),
        ("share/" + package_name + "/models/rl_grasp/gq5d_trt", glob("models/rl_grasp/gq5d_trt/*.onnx")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Federico Urbini",
    maintainer_email="federico@example.invalid",
    description="Handover persona-robot sul Franka FR3: stessa struttura di kuka_thales_experiments (repo kuka-thales)",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pose_server = franka_thales_experiments.nodes.pose_server:main",
            # handover (tesi Federico Urbini, port from franka_experiments)
            "hand_tracker = franka_thales_experiments.nodes.hand_tracker:main",
            "hand_distance = franka_thales_experiments.nodes.hand_distance:main",
            "object_in_hand = franka_thales_experiments.nodes.object_in_hand:main",
            "obstacle_distance = franka_thales_experiments.nodes.obstacle_distance:main",
            "handeye_calibration = franka_thales_experiments.nodes.handeye_calibration:main",
            "handeye_calibration_d405 = franka_thales_experiments.nodes.handeye_calibration_d405:main",
            "ruckig_follower = franka_thales_experiments.nodes.ruckig_follower:main",
            "handover_manager = franka_thales_experiments.nodes.handover_manager:main",
            # voice commands "hey robot: ..." (10/11/2026; Silero VAD + Moonshine + Kokoro, as in the HRAI project)
            "voice_microphone = franka_thales_experiments.nodes.voice_microphone:main",
            "voice_speech = franka_thales_experiments.nodes.voice_speech:main",
            "voice = franka_thales_experiments.nodes.voice:main",
            "voice_commands = franka_thales_experiments.nodes.voice_commands:main",
        ],
    },
)
