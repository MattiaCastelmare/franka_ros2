"""Workspace rows (tool floor / ceiling / reach), kuka-thales 10/11/2026.

On the KUKA (9/11/2026) getting away from a person the CBF pushed the gripper to 12 cm from the table.
On the FR3 the rows are off by default (fr3_control.yaml workspace_rows_enabled) until the bench is measured.
"""

import numpy as np
import pytest

from franka_experiments.utils.cbf_state_rows import (
    G_WS, GROUP_NAMES, HARD_GROUPS, N_SLACK, WORKSPACE_POINTS, workspace_rows)

NV = 7
KW = dict(z_min=0.20, z_max=0.75, reach_max=0.72, horizon=0.15, label='tip')



def _row(rows, tag):
    return [r for r in rows if r[3].startswith(tag)]


def test_workspace_is_its_own_hard_family():
    assert G_WS == N_SLACK - 1 and GROUP_NAMES[G_WS] == 'ws' and G_WS in HARD_GROUPS


def test_no_rows_in_the_middle_of_the_box():
    J = np.eye(3, NV)
    assert workspace_rows(np.array([0.0, 0.5, 0.45]), J, np.zeros(3), np.zeros(3), **KW) == []


def test_floor_row_pushes_up():
    J = np.eye(3, NV)
    rows = workspace_rows(np.array([0.0, 0.5, 0.25]), J, np.zeros(3), np.zeros(3), **KW)
    (a, h, jdq, lbl), = _row(rows, 'ws:z-')
    assert h == pytest.approx(0.05) and a[2] == 1.0 and lbl == 'ws:z-@tip'


def test_ceiling_and_reach_rows():
    J = np.eye(3, NV)
    p = np.array([0.0, 0.65, 0.70])
    rows = workspace_rows(p, J, np.zeros(3), np.zeros(3), **KW)
    (a, h, _, _), = _row(rows, 'ws:z+')
    assert h == pytest.approx(0.05) and a[2] == -1.0
    (a, h, jdq, _), = _row(rows, 'ws:r')
    assert h == pytest.approx(0.07)
    assert np.allclose(a[:3], [0.0, -1.0, 0.0])          # −u along +y
    assert jdq == pytest.approx(0.0)


def test_reach_row_curvature_term():
    """Moving tangentially at v the radius grows as v^2/r: ḧ = −v²/r with q̈ = 0."""
    J = np.eye(3, NV)
    p = np.array([0.0, 0.65, 0.45])
    v = np.array([0.3, 0.0, 0.0])
    (_, _, jdq, _), = _row(workspace_rows(p, J, np.zeros(3), v, **KW), 'ws:r')
    assert jdq == pytest.approx(-(0.3 ** 2) / 0.65)




def test_the_points_are_the_flange_and_the_hand_tcp():
    assert [f for f, _ in WORKSPACE_POINTS] == ['fr3_link8', 'fr3_link8']
    assert WORKSPACE_POINTS[1][1] == pytest.approx((0.0, 0.0, 0.1034))
