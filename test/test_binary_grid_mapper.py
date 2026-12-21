"""
Unit test of BinaryGridMapper
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/binary")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from binary_grid_mapper import BinaryGridMapper
from scan_point import ScanPoint
from state import State


def occupied_indices(binary_map):
    # Same occupancy threshold used by BinaryMap.draw_map()
    return [
        i
        for i in range(binary_map.map.all_grids_num)
        if binary_map.map.get_grid_data(i).get_data() > 0.5
    ]


def test_update_marks_expected_cell_for_transformed_lidar_point():
    # 10[m] x 10[m] map with 1[m] cells centered at (0, 0), spanning [-5, 5) x [-5, 5)
    # Sensor mounted 1[m] ahead of vehicle origin with zero lateral offset and zero yaw
    sensor_params = SimpleNamespace(INST_LON_M=1.0, INST_LAT_M=0.0, INST_YAW_RAD=0.0)
    mapper = BinaryGridMapper(
        width_m=10.0,
        height_m=10.0,
        resolution_m=1.0,
        center_x_m=0.0,
        center_y_m=0.0,
        sensor_params=sensor_params,
    )

    # Point at (1.5, 0.5) in sensor frame -> (1.0 + 1.5, 0.0 + 0.5) = (2.5, 0.5) in vehicle frame
    # Vehicle at (1, 1) with yaw = pi/2 (cos = 0, sin = 1):
    #   global_x = 1.0 + 2.5 * cos(pi/2) - 0.5 * sin(pi/2) = 1.0 - 0.5 = 0.5
    #   global_y = 1.0 + 2.5 * sin(pi/2) + 0.5 * cos(pi/2) = 1.0 + 2.5 = 3.5
    # Grid index on 10x10 map from (-5, -5):
    #   x_idx = floor(0.5 + 5) = 5, y_idx = floor(3.5 + 5) = 8
    #   cell index = y_idx * 10 + x_idx = 8 * 10 + 5 = 85
    state = State(x_m=1.0, y_m=1.0, yaw_rad=math.pi / 2.0)
    point = ScanPoint(math.hypot(1.5, 0.5), math.atan2(0.5, 1.5), 1.5, 0.5)

    mapper.update([point], state)

    assert occupied_indices(mapper.map) == [85]
