"""Every par('name') without a default in the nodes has its value in config/params/<node>.yaml (27/11/2026: the parameter
values live only in the YAML), and every YAML key is used."""
import ast
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..', 'franka_thales_experiments')
CONFIG = os.path.join(HERE, '..', 'config', 'params')
FILES = {'handover_manager': ['follow/params.py', 'nodes/handover_manager.py', 'follow/franka_hand.py', 'follow/give_force.py'], 'ruckig_follower': ['nodes/ruckig_follower.py'],
         'voice_microphone': ['nodes/voice_microphone.py'], 'voice_whisper': ['nodes/voice_whisper.py'],
         'voice_speech': ['nodes/voice_speech.py'], 'd455_object': ['nodes/d455_object.py'], 'voice_commands': ['nodes/voice_commands.py'],
         'object_in_hand': ['nodes/object_in_hand.py']}  # FR3: the grasp pose node (scripts/grasp_pose_rl.py) keeps the FR3 node's own parameter declarations


def names_without_default(files):
    out = set()
    for f in files:
        for n in ast.walk(ast.parse(open(os.path.join(PKG, f)).read())):
            if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'par' and len(n.args) == 1
                    and isinstance(n.args[0], ast.Constant)):
                out.add(n.args[0].value)
    return out


def test_every_parameter_has_its_yaml_value_and_back():
    for node, files in FILES.items():
        values = yaml.safe_load(open(os.path.join(CONFIG, f'{node}.yaml')))
        used = names_without_default(files)
        assert used - set(values) == set(), (node, sorted(used - set(values)))
        assert set(values) - used == set(), (node, sorted(set(values) - used))
