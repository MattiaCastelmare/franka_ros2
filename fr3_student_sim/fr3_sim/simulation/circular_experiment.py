"""Resolve the shared circular experiment before spawning or controlling the robot."""
from copy import deepcopy
from pathlib import Path

import yaml


def resolve_circular_experiment(task, wall, experiment=None):
    """Apply the singular experiment's shared pose, geometry and SVD settings."""
    if experiment:
        task = deepcopy(task)
        task.setdefault('circle', {})['experiment'] = experiment
    experiment = task.get('circle', {}).get('experiment', 'normal')
    if experiment not in ('normal', 'singular'):
        raise ValueError('circle.experiment must be normal or singular')
    if experiment == 'normal':
        return task, wall

    profile_path = Path(__file__).resolve().parents[2] / 'config' / 'circle_singular.yaml'
    if not profile_path.is_file():
        from ament_index_python.packages import get_package_share_directory
        profile_path = Path(get_package_share_directory('fr3_student_sim')) / 'config' / 'circle_singular.yaml'
    with profile_path.open() as stream:
        profile = yaml.safe_load(stream)
    task, wall = deepcopy(task), deepcopy(wall)
    task['initial_q'] = profile['initial_q']
    task['circle'].update(profile['circle'])
    tracking = task.setdefault('tracking', {})
    tracking['singularity'] = dict(profile['singularity'], **tracking.get('singularity', {}))
    wall.update(profile['wall'])
    if 'mass_minimization' in task:
        task['mass_minimization'].update(profile.get('mass_minimization', {}))
        task['mass_minimization']['direction'] = list(wall['normal'])
    return task, wall
