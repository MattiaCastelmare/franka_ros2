#!/usr/bin/env python3
"""Rebuild the per-cell logger plots (joint_positions.png, cbf_min_h.png, ...) deleted on 2026-12-20 (C-130).

Usage: replot_experiment_log.py <experiment_log.csv[.zst]> <output_dir> [d_safe]

It runs the plotting methods of `franka_experiments/nodes/experiment_logger.py` (read only, unmodified) on the kept
CSV, without ROS: the ROS imports are stubbed. Needs matplotlib and numpy (scipy for the same smoothing), and the
`zstd` command for .zst input. `d_safe` (default 0.10) only draws the dashed line in min_distance.png.
"""
import csv, importlib.util, io, math, pathlib, subprocess, sys, types
from unittest import mock

SRC = pathlib.Path(__file__).resolve().parents[4] / 'franka_experiments/franka_experiments/nodes/experiment_logger.py'


class _Stub(types.ModuleType):
    __path__ = []

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        return type(name, (), {}) if name[0].isupper() else mock.MagicMock()


class _Finder:
    ROOTS = ('rclpy', 'sensor_msgs', 'std_msgs', 'geometry_msgs', 'franka_msgs', 'franka_experiments', 'builtin_interfaces',
             'rcl_interfaces', 'tf2_ros', 'visualization_msgs', 'ament_index_python', 'nav_msgs', 'pinocchio')

    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in self.ROOTS:
            return importlib.util.spec_from_loader(name, self)

    def create_module(self, spec):
        return _Stub(spec.name)

    def exec_module(self, module):
        pass


def _safe_float(x, default=float('nan')):
    """Same as franka_experiments/utils/math_utils.py::_safe_float (that module imports ROS message types)."""
    try:
        y = float(x)
        return y if math.isfinite(y) else default
    except Exception:
        return default


def main():
    src, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    d_safe = float(sys.argv[3]) if len(sys.argv) > 3 else 0.10
    raw = subprocess.run(['zstd', '-dc', str(src)], check=True, stdout=subprocess.PIPE).stdout if src.suffix == '.zst' \
        else src.read_bytes()
    sys.meta_path.insert(0, _Finder())
    spec = importlib.util.spec_from_file_location('experiment_logger_src', SRC)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod._safe_float = _safe_float
    cls = next(c for c in vars(mod).values() if isinstance(c, type) and '_plot_joint_family' in vars(c))
    obj = cls.__new__(cls)
    obj.rows = list(csv.DictReader(io.StringIO(raw.decode())))
    out.mkdir(parents=True, exist_ok=True)
    obj.run_dir, obj.d_safe = out, d_safe
    cols = obj.rows[0].keys()
    obj.max_cbf_entries = sum(1 for c in cols if c.startswith('cbf') and c.endswith('_link'))
    obj.comm_degraded_count = 0   # title text of comm_health.png only; not stored in the CSV
    for prefix, title, unit, name in (
            ('q', 'Joint position', 'rad', 'joint_positions.png'),
            ('qdot', 'Joint velocity', 'rad/s', 'joint_velocities.png'),
            ('qddot', 'Joint acceleration', 'rad/s²', 'joint_accelerations.png'),
            ('tau_effort', 'Joint effort / measured torque', 'Nm', 'joint_effort_torques.png'),
            ('tau_cmd', 'Commanded torque', 'Nm', 'joint_commanded_torques.png')):
        obj._plot_joint_family(prefix, title, unit, name)
    for f in ('_plot_cbf_min_h', '_plot_cbf_links', '_plot_min_distance', '_plot_velocity_filter_effect', '_plot_norms',
              '_plot_comm_health'):
        if hasattr(obj, f):
            getattr(obj, f)()
    print('\n'.join(sorted(p.name for p in out.glob('*.png'))))


if __name__ == '__main__':
    main()
