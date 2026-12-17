"""
test_sensors.py

Author: Ayyappan
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from sensors import Sensors
from state import State


def test_sensors_without_any_sensor_returns_defaults():
    # no LiDAR and no GNSS installed
    sensors = Sensors()
    state = State()

    assert sensors.get_point_cloud_from_lidar() == []
    assert sensors.get_lidar_global_x_m() == 0.0
    assert sensors.get_lidar_global_y_m() == 0.0
    assert sensors.get_xy_pos_from_gnss() is None

    # each function runs without an error when there is no sensor
    sensors.install(state)
    sensors.update_data(state)
    sensors.draw_data(None, [], state)
