"""
ransac_line_fitting.py

Title: RANSAC Line Fitting
Description: Finds a wall in a LiDAR scan with RANSAC, while a least-squares line of the same points is pulled away by the obstacles in front of the wall
Author: Mohammed Shoaib Choudry
"""

# import path setting
import sys
from pathlib import Path

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "visualization")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "vehicle")
sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "sensors")
sys.path.append(abs_dir_path + relative_path + "sensors/lidar")
sys.path.append(abs_dir_path + relative_path + "detection/ransac")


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
from ransac_line_fitter import RansacLineFitter, RansacLineDetector, required_iterations


# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True


def main():
    """
    Main process function
    """

    # set simulation parameters
    x_lim, y_lim = MinMax(-5, 45), MinMax(-15, 20)
    gif_path = str(Path(__file__).absolute().with_suffix(".gif"))
    vis = GlobalXYVisualizer(x_lim, y_lim, TimeParameters(span_sec=20), show_zoom=False, gif_name=gif_path)

    # a wall of 40 m x 1 m (length_m and width_m are half sizes) and
    # three small obstacles between the wall and the vehicle's path
    obst_list = ObstacleList()
    obst_list.add_obstacle(Obstacle(State(x_m=20.0, y_m=8.0), length_m=20.0, width_m=0.5))
    obst_list.add_obstacle(Obstacle(State(x_m=8.0, y_m=4.0), length_m=0.8, width_m=0.8))
    obst_list.add_obstacle(Obstacle(State(x_m=18.0, y_m=5.0), length_m=1.0, width_m=0.6))
    obst_list.add_obstacle(Obstacle(State(x_m=28.0, y_m=3.5), length_m=0.6, width_m=1.0))
    vis.add_object(obst_list)

    # RANSAC iterations for a success probability of 0.99 when only half
    # of the points are on the wall: N = log(1 - 0.99) / log(1 - 0.5^2) = 17
    fitter = RansacLineFitter(distance_threshold_m=0.2,
                              max_iterations=required_iterations(0.99, 0.5),
                              seed=0)

    # create vehicle instance driving along the wall
    detector = RansacLineDetector(fitter)
    spec = VehicleSpecification(area_size_m=20.0) # spec instance
    lidar = OmniDirectionalLidar(obst_list, SensorParameters(lon_m=spec.wheel_base_m/2)) # lidar instance
    vehicle = FourWheelsVehicle(State(speed_mps=1.5, color=spec.color), spec,
                                sensors=Sensors(lidar=lidar), detector=detector,
                                show_zoom=False)
    vis.add_object(vehicle)

    # plot figure is not shown when executed as unit test
    if not show_plot: vis.not_show_plot()

    # show plot figure
    vis.draw()

    return detector, obst_list


# execute main process
if __name__ == "__main__":
    main()
