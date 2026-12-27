"""
log_odds_grid_map_construction.py

Title: Log-odds Occupancy Grid Map
Description: Updates each cell's occupancy with log-odds along LiDAR rays, which clears the trail a moving obstacle leaves in a binary map
Author: Akshaj V Nair
"""

# import path setting
import sys
import numpy as np
from pathlib import Path

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "visualization")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "vehicle")
sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "sensors")
sys.path.append(abs_dir_path + relative_path + "sensors/lidar")
sys.path.append(abs_dir_path + relative_path + "mapping/binary")
sys.path.append(abs_dir_path + relative_path + "mapping/log_odds")
sys.path.append(abs_dir_path + relative_path + "course/cubic_spline_course")
sys.path.append(abs_dir_path + relative_path + "control/pure_pursuit")


# import component modules
from global_xy_visualizer import GlobalXYVisualizer
from min_max import MinMax
from time_parameters import TimeParameters
from vehicle_specification import VehicleSpecification
from state import State
from four_wheels_vehicle import FourWheelsVehicle
from obstacle import Obstacle
from obstacle_list import ObstacleList
from sensors import Sensors
from sensor_parameters import SensorParameters
from omni_directional_lidar import OmniDirectionalLidar
from binary_grid_mapper import BinaryGridMapper
from log_odds_grid_mapper import LogOddsGridMapper
from cubic_spline_course import CubicSplineCourse
from pure_pursuit_controller import PurePursuitController


# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True

# the moving obstacle crosses the course ahead of the vehicle, at 0.8 m/s toward +y
MOVING_OBSTACLE_START_XY_M = (30.0, -4.0)
MOVING_OBSTACLE_SPEED_MPS = 0.8


def run(mapper_name: str, gif_name: str) -> BinaryGridMapper | LogOddsGridMapper:
    """
    Function to run the scene of binary_grid_map_construction plus one moving obstacle.
    The static obstacle at x=30 is farther up than there, out of the moving obstacle's way
    mapper_name: "binary" for BinaryGridMapper, "log_odds" for LogOddsGridMapper
    gif_name: GIF file's name, saved with --save-gif
    Return: The mapper object, with the map built during the run
    """

    # set simulation parameters
    x_lim, y_lim = MinMax(-5, 55), MinMax(-20, 25)
    vis = GlobalXYVisualizer(x_lim, y_lim, TimeParameters(span_sec=25), show_zoom=False, gif_name=gif_name)

    # create course data instance
    course = CubicSplineCourse([0.0, 10.0, 25, 40, 50],
                               [0.0, 4, -12, 20, -13],
                               20)
    vis.add_object(course)

    # create obstacle instances: the static ones of binary_grid_map_construction
    # (with the one at x=30 moved from y=15 to y=21), and one moving
    obst_list = ObstacleList()
    obst_list.add_obstacle(Obstacle(State(x_m=10.0, y_m=15.0), length_m=10, width_m=8))
    obst_list.add_obstacle(Obstacle(State(x_m=40.0, y_m=0.0), length_m=2, width_m=10))
    obst_list.add_obstacle(Obstacle(State(x_m=10.0, y_m=-10.0, yaw_rad=np.deg2rad(45)), length_m=5, width_m=5))
    obst_list.add_obstacle(Obstacle(State(x_m=30.0, y_m=21.0, yaw_rad=np.deg2rad(10)), length_m=5, width_m=2))
    obst_list.add_obstacle(Obstacle(State(x_m=50.0, y_m=15.0, yaw_rad=np.deg2rad(-78)), length_m=5, width_m=2))
    obst_list.add_obstacle(Obstacle(State(x_m=25.0, y_m=0.0), length_m=2, width_m=2))
    obst_list.add_obstacle(Obstacle(State(x_m=35.0, y_m=-15.0), length_m=7, width_m=2))
    obst_list.add_obstacle(Obstacle(State(x_m=MOVING_OBSTACLE_START_XY_M[0], y_m=MOVING_OBSTACLE_START_XY_M[1],
                                          yaw_rad=np.deg2rad(90), speed_mps=MOVING_OBSTACLE_SPEED_MPS),
                                    length_m=2, width_m=2))
    vis.add_object(obst_list)

    # create vehicle instance
    spec = VehicleSpecification()
    pure_pursuit = PurePursuitController(spec, course)
    sensor_params = SensorParameters(lon_m=spec.wheel_base_m/2, max_m=15, dist_std_rate=0.05)
    lidar = OmniDirectionalLidar(obst_list, sensor_params)
    if mapper_name == "binary":
        mapper = BinaryGridMapper(sensor_params=sensor_params, center_x_m=25.0, center_y_m=5.0)
    else:
        mapper = LogOddsGridMapper(sensor_params=sensor_params, center_x_m=25.0, center_y_m=5.0)
    vehicle = FourWheelsVehicle(State(color=spec.color), spec,
                                controller=pure_pursuit,
                                sensors=Sensors(lidar=lidar),
                                mapper=mapper,
                                show_zoom=False)
    vis.add_object(vehicle)

    # plot figure is not shown when executed as unit test
    if not show_plot: vis.not_show_plot()

    # show plot figure
    vis.draw()

    return mapper


def main() -> tuple:
    """
    Main process function: the same scene with the binary map, then with the log-odds map.
    The moving obstacle leaves a trail of occupied cells in the binary map, which the
    log-odds map clears when later rays pass through those cells.
    A cell only goes back to free when a ray passes through it after the obstacle has left,
    so the part of the trail the vehicle can no longer see (out of range or behind the obstacle) stays.
    Return: The binary and the log-odds mapper objects
    """

    binary = run("binary", abs_dir_path + "/binary_grid_map_with_moving_obstacle.gif")
    log_odds = run("log_odds", abs_dir_path + "/log_odds_grid_map_construction.gif")
    return binary, log_odds


# execute main process
if __name__ == "__main__":
    main()
