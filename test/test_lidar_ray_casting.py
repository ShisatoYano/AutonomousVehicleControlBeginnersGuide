"""
test_lidar_ray_casting.py

Author: maxlongartist
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/obstacle")
from omni_directional_lidar import OmniDirectionalLidar
from sensor_parameters import SensorParameters
from state import State
from obstacle_list import ObstacleList


def test_ray_casting_keeps_nearest_in_bin_and_applies_inclusive_range_limits():
    lidar = OmniDirectionalLidar(
        ObstacleList(),
        SensorParameters(angle_std_scale=0.0, dist_std_rate=0.0),
    )
    distances = [5.0, 10.0, 50.0, 0.3, 7.0, 40.0, 0.5]
    angles = np.deg2rad([0.9, 0.0, 90.0, 180.0, -90.0, 46.0, 30.0]).tolist()

    lidar._ray_casting_filter(distances, angles, State())

    points = lidar.get_point_cloud()
    assert len(points) == 4
    assert [point.get_distance_m() for point in points] == pytest.approx(
        [5.0, 0.5, 40.0, 7.0]
    )
    assert [point.angle_rad for point in points] == pytest.approx(
        np.deg2rad([0.0, 30.0, 46.0, -90.0])
    )
    assert points[-1].get_point_array() == pytest.approx(np.array([[0.0], [-7.0]]))
