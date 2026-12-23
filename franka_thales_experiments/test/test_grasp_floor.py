"""22/12/2026: the height floor of the descents (grasp_floor of the brain)."""
from types import SimpleNamespace

import pytest

from franka_thales_experiments.nodes.handover_manager import grasp_floor


@pytest.mark.parametrize('on, phase, floor', [
    (False, 'DESCEND', 0.18), (False, 'FOLLOW', 0.18),
    (True, 'DESCEND', 0.05), (True, 'PUSH', 0.05), (True, 'GRIP', 0.05), (True, 'FOLLOW', 0.18), (True, 'CONFIRM', 0.18)])
def test_floor(on, phase, floor):
    assert grasp_floor(SimpleNamespace(grasp_under_min_z=on, phase=phase, min_tcp_z=0.18, target_floor=0.05)) == floor
