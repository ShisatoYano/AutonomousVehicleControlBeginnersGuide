"""
test_potential_field_mapper.py

Author: Abdulrhman Yaghi
"""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/potential")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/common")
from potential_field_mapper import PotentialFieldMapper
from state import State
from scan_point import ScanPoint


def cell_value(mapper: PotentialFieldMapper, x_m: float, y_m: float) -> float:
    """Potential stored in the grid cell that contains the position (x_m, y_m)[m]."""
    grid = mapper.map.map
    return grid.get_grid_data(grid.calculate_vector_index_from_position(x_m, y_m)).get_data()


def test_obstacle_is_placed_at_lidar_point_global_position():
    # Sensor mounted 1 m ahead of the vehicle origin, facing forward
    sensor_params = SimpleNamespace(INST_LON_M=1.0, INST_LAT_M=0.0, INST_YAW_RAD=0.0)
    # 10 m x 10 m map with 1 m cells, no attractive potential
    mapper = PotentialFieldMapper(width_m=10.0, height_m=10.0, resolution_m=1.0,
                                  center_x_m=0.0, center_y_m=0.0, sensor_params=sensor_params,
                                  zeta=0.0, eta=8.0, rho=4.0)

    # Vehicle at (0.5, 0.5) facing +y, so the sensor is at (0.5, 1.5).
    # A point 3 m ahead of the sensor lies at (0.5, 4.5) in the global frame.
    point = ScanPoint(3.0, 0.0, 3.0, 0.0)
    mapper.update([point], State(0.5, 0.5, np.pi / 2))

    # Obstacle cell: capped at max_cost
    assert cell_value(mapper, 0.5, 4.5) == pytest.approx(1000.0)
    # 1 m away: 0.5 * 8 * (1/1 - 1/4)^2
    assert cell_value(mapper, 0.5, 3.5) == pytest.approx(2.25)
    # 2 m away: 0.5 * 8 * (1/2 - 1/4)^2
    assert cell_value(mapper, 2.5, 4.5) == pytest.approx(0.25)
    # Where the point would land if the vehicle yaw were ignored: 5.66 m away, beyond rho
    assert cell_value(mapper, 4.5, 0.5) == pytest.approx(0.0)
