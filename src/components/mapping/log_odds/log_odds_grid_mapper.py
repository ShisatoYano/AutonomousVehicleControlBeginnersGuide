"""
log_odds_grid_mapper.py

Author: Akshaj V Nair
"""

from math import cos, sin
from typing import TYPE_CHECKING

from matplotlib.axes import Axes

if TYPE_CHECKING:
    from sensor_parameters import SensorParameters
    from state import State

from log_odds_grid_map import LogOddsGridMap


class LogOddsGridMapper:
    """
    Occupancy grid map construction class with log-odds updates from LiDAR scans.
    It has the same update and draw functions as BinaryGridMapper, so a vehicle can use either.
    """

    def __init__(self, width_m: float = 60.0, height_m: float = 60.0, resolution_m: float = 1.0,
                 center_x_m: float = 0.0, center_y_m: float = 0.0, sensor_params: "SensorParameters | None" = None,
                 l_occ: float = 0.85, l_free: float = -0.4, l_min: float = -4.0, l_max: float = 4.0) -> None:
        """
        Constructor
        width_m: Width size of map[m]
        height_m: Height size of map[m]
        resolution_m: Size of each cell[m]
        center_x_m: Center x position of map[m]
        center_y_m: Center y position of map[m]
        sensor_params: Parameters object of sensor
        l_occ: Log-odds added to the cell at the end of a ray[-]
        l_free: Log-odds added to each cell a ray passes through[-]
        l_min: Lower bound of a cell's log-odds[-]
        l_max: Upper bound of a cell's log-odds[-]
        """

        self.map = LogOddsGridMap(width_m, height_m, resolution_m, center_x_m, center_y_m,
                                  l_occ, l_free, l_min, l_max)
        self.params = sensor_params

    def update(self, point_cloud: list, state: "State") -> None:
        """
        Function to update the map with one LiDAR scan: one ray per returned point,
        from the sensor to the point
        point_cloud: List of points from LiDAR
        state: Vehicle's state to transform into global coordinate
        """

        vehicle_pose = state.x_y_yaw()
        vehicle_x_m, vehicle_y_m, vehicle_yaw_rad = vehicle_pose[0, 0], vehicle_pose[1, 0], vehicle_pose[2, 0]

        # sensor position on global coordinate
        sensor_x_m = vehicle_x_m + self.params.INST_LON_M * cos(vehicle_yaw_rad) - self.params.INST_LAT_M * sin(vehicle_yaw_rad)
        sensor_y_m = vehicle_y_m + self.params.INST_LON_M * sin(vehicle_yaw_rad) + self.params.INST_LAT_M * cos(vehicle_yaw_rad)

        for point in point_cloud:
            point_x_m, point_y_m = point.get_transformed_data(self.params.INST_LON_M, self.params.INST_LAT_M,
                                                              self.params.INST_YAW_RAD,
                                                              vehicle_x_m, vehicle_y_m, vehicle_yaw_rad)
            self.map.update_ray(sensor_x_m, sensor_y_m, point_x_m, point_y_m)

    def draw(self, axes: Axes, elems: list) -> None:
        """
        Function to draw map data
        axes: Axes object of figure
        elems: List of plot object
        """

        self.map.draw_map(axes, elems)
