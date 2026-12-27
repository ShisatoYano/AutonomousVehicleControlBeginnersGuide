"""
Test of SensorParameters

Author: little-yuxi
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from sensor_parameters import SensorParameters
from state import State


@pytest.mark.parametrize(
    ("yaw_deg", "expected_x_m", "expected_y_m"),
    [(0.0, 12.0, 6.0), (90.0, 9.0, 7.0), (180.0, 8.0, 4.0)],
)
def test_global_position_includes_sensor_mounting_offset(
    yaw_deg: float, expected_x_m: float, expected_y_m: float
) -> None:
    params = SensorParameters(lon_m=2.0, lat_m=1.0)
    state = State(x_m=10.0, y_m=5.0, yaw_rad=np.deg2rad(yaw_deg))

    params.calculate_global_pos(state)

    assert params.get_global_x_m() == pytest.approx(expected_x_m)
    assert params.get_global_y_m() == pytest.approx(expected_y_m)
