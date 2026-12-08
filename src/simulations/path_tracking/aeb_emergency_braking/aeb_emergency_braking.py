"""
aeb_emergency_braking.py

Title: Automatic Emergency Braking
Description: Brakes for a standing obstacle when LiDAR time to collision becomes unsafe
Author: Lenin Mookiah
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
sys.path.append(abs_dir_path + relative_path + "course/cubic_spline_course")
sys.path.append(abs_dir_path + relative_path + "control/aeb")

# import component modules
from aeb_controller import AebController
from cubic_spline_course import CubicSplineCourse
from four_wheels_vehicle import FourWheelsVehicle
from global_xy_visualizer import GlobalXYVisualizer
from min_max import MinMax
from obstacle import Obstacle
from obstacle_list import ObstacleList
from omni_directional_lidar import OmniDirectionalLidar
from sensor_parameters import SensorParameters
from sensors import Sensors
from state import State
from time_parameters import TimeParameters
from vehicle_specification import VehicleSpecification


show_plot = True

DEFAULT_BRAKE_DECEL_MPS2 = 3.0
# This equals VehicleSpecification's default maximum acceleration/deceleration,
# so the demo never brakes harder than the modelled vehicle can. At 30 km/h,
# the theoretical latest threshold is v / (2 * a_brake) = 8.33 / 6 = 1.39 s;
# the 2.0 s default leaves room for discrete LiDAR updates.
DEFAULT_TTC_THRESHOLD_S = 2.0
OBSTACLE_X_M = 50.0
OBSTACLE_HALF_LENGTH_M = 2.0


def stopping_gap_m(vehicle: FourWheelsVehicle, obstacle: Obstacle) -> float:
    """
    Return the longitudinal clearance between vehicle and obstacle[m].

    vehicle: Vehicle travelling along the positive x-axis
    obstacle: Standing obstacle aligned with the x-axis
    """

    vehicle_front_x_m = vehicle.state.get_x_m() + vehicle.spec.f_edge_m
    obstacle_rear_x_m = obstacle.state.get_x_m() - obstacle.length_m
    return obstacle_rear_x_m - vehicle_front_x_m


def main(
    ttc_threshold_s: float = DEFAULT_TTC_THRESHOLD_S,
    brake_decel_mps2: float = DEFAULT_BRAKE_DECEL_MPS2,
) -> tuple[FourWheelsVehicle, float]:
    """
    Run the AEB simulation and return its final vehicle and stopping gap.

    ttc_threshold_s: TTC below which emergency braking starts[s]
    brake_decel_mps2: Positive emergency deceleration magnitude[m/s2]
    """

    x_lim, y_lim = MinMax(-5, 65), MinMax(-12, 12)
    gif_path = str(
        Path(__file__).absolute().parent / "aeb_emergency_braking.gif"
    )
    vis = GlobalXYVisualizer(
        x_lim,
        y_lim,
        TimeParameters(span_sec=10),
        show_zoom=False,
        gif_name=gif_path,
    )

    course = CubicSplineCourse([0, 30, 60, 90], [0, 0, 0, 0], 30)
    vis.add_object(course)

    obstacle = Obstacle(
        State(x_m=OBSTACLE_X_M),
        length_m=OBSTACLE_HALF_LENGTH_M,
        width_m=2.0,
    )
    obstacles = ObstacleList()
    obstacles.add_obstacle(obstacle)
    vis.add_object(obstacles)

    spec = VehicleSpecification(area_size_m=20.0)
    lidar = OmniDirectionalLidar(
        obstacles, SensorParameters(lon_m=spec.wheel_base_m / 2.0)
    )
    sensors = Sensors(lidar=lidar)
    controller = AebController(
        spec, course, sensors, ttc_threshold_s, brake_decel_mps2
    )
    vehicle = FourWheelsVehicle(
        State(speed_mps=course.max_speed_mps(), color=spec.color),
        spec,
        controller=controller,
        sensors=sensors,
        show_zoom=False,
    )
    vis.add_object(vehicle)

    if not show_plot:
        vis.not_show_plot()

    vis.draw()

    return vehicle, stopping_gap_m(vehicle, obstacle)


if __name__ == "__main__":
    main()
