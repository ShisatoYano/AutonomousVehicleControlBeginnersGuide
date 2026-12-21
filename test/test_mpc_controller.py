"""
test_mpc_controller.py

Unit test of MPCController.update(). The vehicle drives along a straight
course on the x axis. Each test puts it at a known place, calls update() and
checks a result that follows from the controller's rules: the steering sign on
each side of the course, the steering limit, the yaw rate from the bicycle
model, and the brake latch near the goal. No plot is drawn.

Author: Adam Amzar
"""

import math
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
# A fresh controller looks for its reference point among the first 60 course points
# (6 m at 0.1 m resolution), so the vehicle starts inside them.
START_X_M = 3.0
# The course ends at x = 59.9 m. The controller latches its brake within 2 m of it.
NEAR_GOAL_X_M = 59.0


@pytest.fixture
def straight_course() -> CubicSplineCourse:
    x_points = [0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    y_points = [0.0] * len(x_points)
    return CubicSplineCourse(x_points, y_points, 10.0)


def make_controller(course: CubicSplineCourse | None) -> MPCController:
    return MPCController(VehicleSpecification(), course, visualize_optimal_traj=False)


def update_at(controller: MPCController, x_m: float, y_m: float, speed_mps: float = SPEED_MPS) -> None:
    controller.update(State(x_m=x_m, y_m=y_m, yaw_rad=0.0, speed_mps=speed_mps), TIME_S)


def test_without_a_course_all_targets_are_zero_and_speed_is_kept() -> None:
    controller = make_controller(None)

    controller.update(State(x_m=1.0, y_m=2.0, yaw_rad=0.3, speed_mps=4.0), TIME_S)

    assert controller.get_target_steer_rad() == 0.0
    assert controller.get_target_accel_mps2() == 0.0
    assert controller.get_target_yaw_rate_rps() == 0.0
    assert controller.target_speed_mps == 4.0


def test_no_steering_when_on_the_course_and_heading_along_it(straight_course: CubicSplineCourse) -> None:
    controller = make_controller(straight_course)

    update_at(controller, START_X_M, 0.0)

    assert controller.solver_success
    assert controller.get_target_steer_rad() == pytest.approx(0.0, abs=1e-6)


def test_steers_right_when_the_vehicle_is_left_of_the_course(straight_course: CubicSplineCourse) -> None:
    # The course runs along +x, so y > 0 is the left side. Turning right is a negative angle.
    controller = make_controller(straight_course)

    update_at(controller, START_X_M, 1.0)

    assert controller.solver_success
    assert controller.get_target_steer_rad() < 0.0


def test_steers_left_when_the_vehicle_is_right_of_the_course(straight_course: CubicSplineCourse) -> None:
    controller = make_controller(straight_course)

    update_at(controller, START_X_M, -1.0)

    assert controller.solver_success
    assert controller.get_target_steer_rad() > 0.0


@pytest.mark.parametrize("y_m", [3.0, -3.0])
def test_steering_stays_within_the_limit_far_from_the_course(straight_course: CubicSplineCourse, y_m: float) -> None:
    controller = make_controller(straight_course)

    update_at(controller, START_X_M, y_m)

    assert abs(controller.get_target_steer_rad()) <= controller.max_steer


def test_yaw_rate_follows_the_bicycle_model(straight_course: CubicSplineCourse) -> None:
    controller = make_controller(straight_course)

    update_at(controller, START_X_M, 1.0)

    steer_rad = controller.get_target_steer_rad()
    expected = SPEED_MPS / VehicleSpecification().wheel_base_m * math.tan(steer_rad)
    assert controller.get_target_yaw_rate_rps() == pytest.approx(expected)


@pytest.mark.parametrize("speed_mps, expected_accel_mps2", [(3.0, -2.0), (0.5, -1.0), (0.04, 0.0)])
def test_near_the_goal_it_brakes_in_proportion_to_speed(
    straight_course: CubicSplineCourse, speed_mps: float, expected_accel_mps2: float
) -> None:
    # Within 2 m of the goal: accel = -max_accel * min(speed, 1) (max_accel is 2),
    # and 0 once the speed is at most 0.05 m/s. Steering is 0.
    controller = make_controller(straight_course)

    update_at(controller, NEAR_GOAL_X_M, 0.0, speed_mps)

    assert controller.get_target_accel_mps2() == pytest.approx(expected_accel_mps2)
    assert controller.get_target_steer_rad() == 0.0
    assert controller.get_target_yaw_rate_rps() == 0.0


def test_the_brake_latch_does_not_release_away_from_the_goal(straight_course: CubicSplineCourse) -> None:
    controller = make_controller(straight_course)
    # Off the course, the controller steers, so the latch has a steering to reset.
    update_at(controller, START_X_M, 1.0, 3.0)
    assert controller.get_target_steer_rad() != 0.0

    update_at(controller, NEAR_GOAL_X_M, 0.0, 3.0)
    assert controller.get_target_steer_rad() == 0.0

    # Far from the goal and off the course, a controller that resumed tracking would steer.
    update_at(controller, 30.0, 1.0, 3.0)

    assert controller.get_target_steer_rad() == 0.0
    assert controller.get_target_accel_mps2() == pytest.approx(-2.0)


@pytest.mark.parametrize("x_m", [3.0, 10.0, 30.0])
def test_first_update_keeps_the_speed_anywhere_on_the_course(straight_course: CubicSplineCourse, x_m: float) -> None:
    # 10 and 30 m are past the first 60 course points (6 m), where the first
    # update used to get a reference behind the vehicle and brake at -2 m/s^2 (#540).
    controller = make_controller(straight_course)

    update_at(controller, x_m, 0.0)

    assert abs(controller.get_target_accel_mps2()) < 0.2
