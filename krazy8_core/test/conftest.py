from pathlib import Path

import numpy as np
import pytest
import yaml

from krazy8_core.geometry import window_from_pose
from krazy8_core.params import Params

CONFIG = Path(__file__).parent.parent / "config"


@pytest.fixture
def params():
    return Params.from_dict(yaml.safe_load((CONFIG / "example.yaml").read_text()))


@pytest.fixture
def mission(params):
    """Example mission: (window, origins (3, 3), goal on the other side of the wall)."""
    m = yaml.safe_load((CONFIG / "example_mission.yaml").read_text())
    window = window_from_pose(m["window_center"], m["window_quat"], params.window_normal_axis,
                              params.min_normal_horizontal)
    return window, np.array(m["origins"]), np.array(m["goal"])
