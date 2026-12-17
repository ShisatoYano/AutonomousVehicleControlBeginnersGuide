"""
test_cost_grid_mapper.py

Author: Ayyappan
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/cost")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from cost_grid_mapper import CostGridMapper
from scan_point import ScanPoint
from state import State


def test_update_adds_cost_increment_to_the_cell_of_a_lidar_point():
    # 10[m] x 10[m] map with 1[m] grids, from (-5, -5) to (5, 5)
    sensor_params = SimpleNamespace(INST_LON_M=1.0, INST_LAT_M=0.0, INST_YAW_RAD=0.0)
    mapper = CostGridMapper(width_m=10.0, height_m=10.0, resolution_m=1.0,
                            center_x_m=0.0, center_y_m=0.0,
                            sensor_params=sensor_params)

    # vehicle at (1, 1) facing +y, point at (1.5, 0.5) in the sensor frame
    state = State(x_m=1.0, y_m=1.0, yaw_rad=math.pi / 2)
    point = ScanPoint(0.0, 0.0, 1.5, 0.5)

    mapper.update([point], state, cost_increment=2.0)
    mapper.update([point], state, cost_increment=3.0)

    # the point's global position is (0.5, 3.5), so 2.0 + 3.0 reach that cell
    assert mapper.map.get_cost(0.5, 3.5) == 5.0
    # (3.5, 1.5) is where the point would be without the vehicle's yaw
    assert mapper.map.get_cost(3.5, 1.5) == 0.0
