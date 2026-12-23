"""The D405 in the robot mask of the obstacle distances (23/12/2026)."""
import importlib.util
from pathlib import Path

import numpy as np
import yaml

from franka_thales_experiments.utils.tool_geometry import d405_shapes, sample_tool

ROOT = Path(__file__).resolve().parents[1]
EXT = yaml.safe_load((ROOT / 'config/d405_extrinsics.yaml').read_text())


def launch():
    spec = importlib.util.spec_from_file_location('handover_launch', ROOT / 'launch/handover.launch.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_the_file_has_the_calibrated_mount():
    cfg = yaml.safe_load((ROOT / 'config/fr3_complete.yaml').read_text())
    assert cfg['meshes']['tool_shapes'] == d405_shapes(EXT)


def test_the_lens_is_inside_and_the_support_reaches_the_flange():
    lens = np.array([EXT['translation'][k] for k in 'xyz'])
    body, support, plug = (sample_tool([s], 4000) for s in d405_shapes(EXT))
    assert np.all(body.min(0) < lens) and np.all(body.max(0) > lens)
    assert support[:, 2].min() < 0.0 and support[:, 2].max() > body[:, 2].min()
    assert np.linalg.norm(plug.mean(0) - body.mean(0)) < 0.06
    assert max(np.linalg.norm(p - lens, axis=1).max() for p in (body, support, plug)) < 0.10   # no wide blind zone


def test_the_mask_follows_the_calibration_in_use(monkeypatch, tmp_path):
    m, path = launch(), str(ROOT / 'config/fr3_complete.yaml')
    monkeypatch.delenv('FR3_D405_EXTRINSICS', raising=False)
    assert yaml.safe_load(open(m.robot_mask_config(path)))['meshes']['tool_shapes'] == d405_shapes(EXT)
    monkeypatch.setenv('FR3_D405_EXTRINSICS', str(ROOT / 'config/d405_extrinsics_scotch_22-12.yaml'))
    s = yaml.safe_load(open(m.robot_mask_config(path)))['meshes']['tool_shapes']
    assert [x['name'] for x in s] == ['d405']   # taped: no support
