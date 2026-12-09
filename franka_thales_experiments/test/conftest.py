import os

import pytest

from franka_thales_experiments.utils.urdf_chain import KinematicChain

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture
def chain():
    return KinematicChain.from_urdf(os.path.join(HERE, "iisy15_chain.urdf"), "base_link", "tool0")
