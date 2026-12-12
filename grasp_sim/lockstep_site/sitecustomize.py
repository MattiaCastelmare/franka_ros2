"""10/12/2026: on PYTHONPATH only in the twin's lockstep mode (GRASP_SIM_LOCKSTEP=1, gemello/sim_franka.launch.py): patches
rclpy.node right after its import (lockstep.py). Ubuntu's own sitecustomize (apport) is not needed in the container."""
import importlib.abc
import importlib.machinery
import os
import sys

if os.environ.get('GRASP_SIM_LOCKSTEP', '0') == '1':
    class _Hook(importlib.abc.MetaPathFinder):
        def find_spec(self, name, path, target=None):
            if name != 'rclpy.node':
                return None
            sys.meta_path.remove(self)
            spec = importlib.machinery.PathFinder.find_spec(name, path)
            if spec is None or spec.loader is None:
                return spec
            orig = spec.loader.exec_module

            def exec_module(module, _orig=orig):
                _orig(module)
                sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                import lockstep
                lockstep.install(module)
            spec.loader.exec_module = exec_module
            return spec

    sys.meta_path.insert(0, _Hook())

if os.environ.get('GRASP_SIM_LINE_TRACE'):   # 12/12: the executed lines of the pipeline (line_trace.py), refactoring check
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import line_trace  # noqa: F401
