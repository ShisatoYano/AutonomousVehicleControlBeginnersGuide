"""Tests for Sensors without a LiDAR or GNSS receiver."""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[1] / "src/components/sensors"))
from sensors import Sensors


def test_readings_without_sensors():
    sensors = Sensors()

    assert sensors.get_point_cloud_from_lidar() == []
    assert sensors.get_lidar_global_x_m() == 0.0
    assert sensors.get_lidar_global_y_m() == 0.0
    assert sensors.get_xy_pos_from_gnss() is None


def test_without_sensors_draws_nothing():
    sensors = Sensors()
    elems = []

    sensors.install(state=None)
    sensors.update_data(state=None)
    sensors.draw_data(axes=None, elems=elems, state=None)

    assert elems == []
