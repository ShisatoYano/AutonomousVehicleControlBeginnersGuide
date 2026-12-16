"""
test_mpc_controller_first_update.py

Unit test of MPCController's first update() far along the course (#540).
The helpers have the same names as in test/test_mpc_controller.py from #449,
so the test function moves into that file once #449 is merged.

Author: cordis12
"""

import sys
from pathlib import Path

import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../src/components/"
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "vehicle")
sys.path.append(abs_dir_path + relative_path + "course/cubic_spline_course")
sys.path.append(abs_dir_path + relative_path + "control/mpc")
from state import State
from vehicle_specification import VehicleSpecification
from cubic_spline_course import CubicSplineCourse
from mpc_controller import MPCController

TIME_S = 0.1
SPEED_MPS = 10.0 / 3.6  # the course's target speed, 10 km/h


@pytest.fixture
def straight_course() -> CubicSplineCourse:
    x_points = [0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    y_points = [0.0] * len(x_points)
    return CubicSplineCourse(x_points, y_points, 10.0)


def make_controller(course: CubicSplineCourse | None) -> MPCController:
    return MPCController(VehicleSpecification(), course, visualize_optimal_traj=False)


def update_at(controller: MPCController, x_m: float, y_m: float, speed_mps: float = SPEED_MPS) -> None:
    controller.update(State(x_m=x_m, y_m=y_m, yaw_rad=0.0, speed_mps=speed_mps), TIME_S)


@pytest.mark.parametrize("x_m", [3.0, 10.0, 30.0])
def test_first_update_keeps_the_speed_anywhere_on_the_course(straight_course: CubicSplineCourse, x_m: float) -> None:
    # 10 and 30 m are past the first 60 course points (6 m), where the first
    # update used to get a reference behind the vehicle and brake at -2 m/s^2.
    controller = make_controller(straight_course)

    update_at(controller, x_m, 0.0)

    assert abs(controller.get_target_accel_mps2()) < 0.2
