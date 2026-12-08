"""
test_lidar_angle_bins.py

Author: Seth Addo
"""

from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/obstacle")
from omni_directional_lidar import OmniDirectionalLidar
from sensor_parameters import SensorParameters
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList


def test_obstacle_straight_ahead_gives_one_point_at_0_deg():
    # one obstacle centered 10 m in front of the vehicle, without sensing noise
    obst_list = ObstacleList()
    obst_list.add_obstacle(Obstacle(State(x_m=10.0, y_m=0.0), length_m=0.5, width_m=3.0))

    params = SensorParameters(lon_m=0.0, lat_m=0.0, angle_std_scale=0.0, dist_std_rate=0.0)
    lidar = OmniDirectionalLidar(obst_list, params)

    state = State(x_m=0.0, y_m=0.0, yaw_rad=0.0)
    lidar.install(state)
    lidar.update(state)

    # 360 deg is the same direction as 0 deg, so it must not give a second point there
    points_at_0_deg = [p for p in lidar.get_point_cloud() if abs(p.angle_rad) < 1e-6]
    assert len(points_at_0_deg) == 1

    # one full turn has 180 bins at 2 deg resolution
    assert lidar.DIST_DB_SIZE == 180
