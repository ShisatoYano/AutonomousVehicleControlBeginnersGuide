"""
test_pure_pursuit_controller.py

Unit test of the look-ahead point, steering angle, yaw rate and acceleration of PurePursuitController

Author: ADAMAMZAR
"""

import sys
import types
from math import atan2, hypot
from pathlib import Path

import pytest

SRC_DIR = str(Path(__file__).absolute().parent) + "/../src"
sys.path.append(SRC_DIR + "/components/state")
sys.path.append(SRC_DIR + "/components/course/cubic_spline_course")
sys.path.append(SRC_DIR + "/components/control/pure_pursuit")
from state import State
from cubic_spline_course import CubicSplineCourse
from pure_pursuit_controller import PurePursuitController


@pytest.fixture
def controller() -> PurePursuitController:
    """The vehicle at the origin, heading along +x at 10 m/s, after one update.

    The course is straight along y = 3 m with a target speed of 54 km/h
    (15 m/s), and the wheelbase is 2 m.
    """
    course = CubicSplineCourse([0.0, 10.0, 20.0, 30.0], [3.0] * 4, 54.0)
    controller = PurePursuitController(types.SimpleNamespace(wheel_base_m=2.0), course)
    state = State(x_m=0.0, y_m=0.0, yaw_rad=0.0, speed_mps=10.0)
    controller.update(state, 0.1)
    return controller


def test_look_ahead_distance_grows_with_speed(controller: PurePursuitController) -> None:
    assert controller.look_ahead_distance_m == pytest.approx(0.3 * 10.0 + 2.0)


def test_look_ahead_point_is_the_first_one_at_least_that_far(controller: PurePursuitController) -> None:
    course = controller.course
    index = controller.target_course_index
    assert (course.point_x_m(index), course.point_y_m(index)) == pytest.approx((4.0, 3.0))
    assert hypot(course.point_x_m(index), course.point_y_m(index)) == pytest.approx(5.0)
    assert hypot(course.point_x_m(index - 1), course.point_y_m(index - 1)) == pytest.approx(4.92, abs=0.01)


def test_acceleration_closes_the_gap_to_the_target_speed(controller: PurePursuitController) -> None:
    assert controller.get_target_accel_mps2() == pytest.approx(1.0 * (15.0 - 10.0))


def test_steering_angle_follows_the_pure_pursuit_law(controller: PurePursuitController) -> None:
    # sin(alpha) = 3 / 5 for the look-ahead point (4, 3), so delta = atan(2 * 2 * 0.6 / 5)
    assert controller.get_target_steer_rad() == pytest.approx(atan2(2.4, 5.0))
    assert controller.get_target_steer_rad() == pytest.approx(0.4475, abs=1e-4)


def test_yaw_rate_follows_the_bicycle_model(controller: PurePursuitController) -> None:
    # tan(delta) = 2.4 / 5 = 0.48, so omega = 10 * 0.48 / 2
    assert controller.get_target_yaw_rate_rps() == pytest.approx(2.4)
