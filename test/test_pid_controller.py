"""
test_pid_controller.py

Unit tests of PidController

Author: Lenin Mookiah
"""

from math import atan2, tan
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

COMPONENTS_DIR = Path(__file__).absolute().parent / "../src/components"
sys.path.append(str(COMPONENTS_DIR / "control/pid"))
sys.path.append(str(COMPONENTS_DIR / "control/stanley"))
sys.path.append(str(COMPONENTS_DIR / "state"))

from pid_controller import PidController
from stanley_controller import StanleyController
from state import State


WHEEL_BASE_M = 2.0
TARGET_SPEED_MPS = 5.0


class StraightCourse:
    """Straight x-axis course with a constant target speed."""

    def search_nearest_point_index(self, state: State) -> int:
        return 0

    def point_speed_mps(self, point_index: int) -> float:
        return TARGET_SPEED_MPS

    def calculate_lonlat_error(
        self, state: State, point_index: int
    ) -> tuple[float, float, float]:
        # The reference point is (state.x, 0) with yaw 0. These formulas are
        # stated here independently so expected test values do not come from
        # the controller implementation.
        error_x_m = 0.0
        error_y_m = state.get_y_m()
        yaw_rad = state.get_yaw_rad()
        error_lon_m = error_x_m
        error_lat_m = error_y_m
        error_yaw_rad = yaw_rad
        return error_lon_m, error_lat_m, error_yaw_rad


def test_first_and_second_update_match_hand_calculation() -> None:
    course = StraightCourse()
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), course)
    first_state = State(x_m=1.0, y_m=1.0, yaw_rad=0.0, speed_mps=2.0)
    time_s = 0.5

    controller.update(first_state, time_s)

    # First derivative is zero; the integral includes e_y * dt on this call.
    expected_first_steer_rad = -(1.0 * 1.0 + 0.0 * (1.0 * time_s) + 1.5 * 0.0)
    assert controller.get_target_steer_rad() == pytest.approx(expected_first_steer_rad)
    assert controller.get_target_yaw_rate_rps() == pytest.approx(
        2.0 * tan(expected_first_steer_rad) / WHEEL_BASE_M
    )
    assert controller.get_target_accel_mps2() == pytest.approx(1.0 * (5.0 - 2.0))

    second_state = State(x_m=2.0, y_m=0.5, yaw_rad=0.0, speed_mps=2.0)
    controller.update(second_state, time_s)

    derivative_error_lat_mps = (0.5 - 1.0) / time_s
    expected_second_steer_rad = -(
        1.0 * 0.5 + 0.0 * ((1.0 + 0.5) * time_s)
        + 0.2 * derivative_error_lat_mps + 1.5 * 0.0
    )
    assert controller.get_target_steer_rad() == pytest.approx(expected_second_steer_rad)
    assert controller.get_target_yaw_rate_rps() == pytest.approx(
        2.0 * tan(expected_second_steer_rad) / WHEEL_BASE_M
    )


def test_heading_term_matches_hand_calculation() -> None:
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), StraightCourse())
    state = State(y_m=0.0, yaw_rad=0.2, speed_mps=2.0)

    controller.update(state, 0.5)

    expected_steer_rad = -(1.5 * 0.2)
    assert controller.get_target_steer_rad() == pytest.approx(expected_steer_rad)
    assert controller.get_target_yaw_rate_rps() == pytest.approx(
        2.0 * tan(expected_steer_rad) / WHEEL_BASE_M
    )


def test_non_positive_time_does_not_update_integral_or_derivative_history() -> None:
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), StraightCourse())
    controller.LATERAL_INTEGRAL_GAIN = 1.0
    controller.update(State(y_m=1.0, speed_mps=2.0), 0.5)

    controller.update(State(y_m=0.8, speed_mps=2.0), 0.0)

    # Integral remains 0.5 m*s and the derivative is zero for this update.
    # The offsets stay inside MAX_STEER_RAD, so the limit does not mask them.
    assert controller.get_target_steer_rad() == pytest.approx(-(0.8 + 0.5))


def test_course_none_update_does_nothing() -> None:
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M))

    controller.update(State(y_m=1.0, speed_mps=2.0), 0.1)

    assert controller.get_target_accel_mps2() == 0.0
    assert controller.get_target_steer_rad() == 0.0
    assert controller.get_target_yaw_rate_rps() == 0.0


def test_pid_and_stanley_steer_in_same_direction() -> None:
    course = StraightCourse()
    spec = SimpleNamespace(wheel_base_m=WHEEL_BASE_M)
    state = State(y_m=1.0, yaw_rad=0.0, speed_mps=2.0)
    pid = PidController(spec, course)
    stanley = StanleyController(spec, course)

    pid.update(state, 0.1)
    stanley.update(state, 0.1)

    expected_stanley_steer_rad = -atan2(0.5 * 1.0, 2.0)
    assert stanley.get_target_steer_rad() == pytest.approx(expected_stanley_steer_rad)
    assert pid.get_target_steer_rad() < 0.0
    assert stanley.get_target_steer_rad() < 0.0


def test_steering_angle_is_limited_to_max_steer_rad() -> None:
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), StraightCourse())
    # A lateral error larger than MAX_STEER_RAD asks the law for |delta| > pi/2,
    # where tan(delta) changes sign and the vehicle would turn away from the course.
    controller.update(State(y_m=3.0, speed_mps=5.0), 0.1)

    assert controller.get_target_steer_rad() == pytest.approx(-controller.MAX_STEER_RAD)
    # The yaw rate keeps the sign the steering angle has.
    assert controller.get_target_yaw_rate_rps() < 0.0


def test_steering_angle_limit_does_not_mask_small_errors() -> None:
    controller = PidController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), StraightCourse())
    controller.update(State(y_m=0.5, speed_mps=5.0), 0.1)

    # 0.5 rad is well inside the limit, so the law's own value comes through.
    assert controller.get_target_steer_rad() == pytest.approx(-0.5)
