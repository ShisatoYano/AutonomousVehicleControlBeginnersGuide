"""
Unit test of NdtGlobalMapper
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/ndt")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from ndt_global_mapper import NdtGlobalMapper
from scan_point import ScanPoint
from state import State


def test_update_puts_lidar_points_in_the_right_cell() -> None:
    sensor_params = SimpleNamespace(
        INST_LON_M=1.0,
        INST_LAT_M=0.0,
        INST_YAW_RAD=0.0,
    )
    mapper = NdtGlobalMapper(
        width_m=10.0,
        height_m=10.0,
        resolution_m=5.0,
        center_x_m=0.0,
        center_y_m=0.0,
        min_points_num=3,
        sensor_params=sensor_params,
    )
    state = State(x_m=1.0, y_m=1.0, yaw_rad=math.pi / 2)
    point_cloud = [
        ScanPoint(0.0, 0.0, 0.5, -1.0),
        ScanPoint(0.0, 0.0, 1.5, -1.0),
        ScanPoint(0.0, 0.0, 0.5, -2.0),
        ScanPoint(0.0, 0.0, 1.5, -2.0),
    ]

    mapper.update(point_cloud, state)

    grid = mapper.map.map.get_grid_data(
        mapper.map.map.calculate_vector_index_from_position(2.5, 3.0)
    )
    assert grid.points_num == 4
    assert grid.mean_x_m == pytest.approx(2.5)
    assert grid.mean_y_m == pytest.approx(3.0)
