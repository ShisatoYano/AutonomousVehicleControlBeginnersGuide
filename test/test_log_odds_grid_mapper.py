"""
test_log_odds_grid_mapper.py

Author: Shizhe Zhang
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/log_odds")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from log_odds_grid_mapper import LogOddsGridMapper
from scan_point import ScanPoint
from state import State


def test_update_traces_the_ray_from_the_sensor_and_uses_the_vehicle_yaw():
    # 10[m] x 10[m] map with 1[m] cells around the origin
    sensor_params = SimpleNamespace(INST_LON_M=1.0, INST_LAT_M=0.0, INST_YAW_RAD=0.0)
    mapper = LogOddsGridMapper(width_m=10.0, height_m=10.0, resolution_m=1.0,
                               center_x_m=0.0, center_y_m=0.0,
                               sensor_params=sensor_params)

    # vehicle at (0.5, 0.5) facing +y, so the sensor mounted 1[m] ahead is at (0.5, 1.5)
    state = State(x_m=0.5, y_m=0.5, yaw_rad=math.pi / 2)
    # one point at (3, 0) in the sensor frame, so its global position is (0.5, 4.5)
    point = ScanPoint(0.0, 0.0, 3.0, 0.0)

    mapper.update([point], state)

    # the cell where the ray ends is more likely occupied
    assert mapper.map.get_probability_at(0.5, 4.5) > 0.5
    # the cells the ray passes through are more likely free
    for y_m in (1.5, 2.5, 3.5):
        assert mapper.map.get_probability_at(0.5, y_m) < 0.5
    # the ray starts at the sensor, so the vehicle's cell stays unknown
    assert mapper.map.get_probability_at(0.5, 0.5) == 0.5
    # without the vehicle's yaw the point would be at (4.5, 0.5), which stays unknown
    assert mapper.map.get_probability_at(4.5, 0.5) == 0.5
