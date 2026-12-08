"""
Unit test of MppiController's weights, smoothing, control limits and cost

Author: abedinm
"""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import numpy.typing as npt
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/mppi")
from mppi_controller import MppiController, _StateView

WHEEL_BASE_M = 2.5


class _FakeCourse:
    """
    Course of one point, so the nearest point is always that point
    """

    def __init__(self, x_m: float, y_m: float, yaw_rad: float, speed_mps: float) -> None:
        self.ref = (x_m, y_m, yaw_rad, speed_mps)

    def search_nearest_point_index(self, state: _StateView) -> int:
        return 0

    def point_x_m(self, index: int) -> float:
        return self.ref[0]

    def point_y_m(self, index: int) -> float:
        return self.ref[1]

    def point_yaw_rad(self, index: int) -> float:
        return self.ref[2]

    def point_speed_mps(self, index: int) -> float:
        return self.ref[3]


def _controller(course: _FakeCourse | None = None, **kwargs: float | list[float]) -> MppiController:
    """
    MppiController with the wheel base it needs
    """
    return MppiController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), course=course, **kwargs)


def _state_column(x_m: float, y_m: float, yaw_rad: float, speed_mps: float) -> npt.NDArray[np.float64]:
    """
    State as the (4, 1) column that _F, _c and _phi take
    """
    return np.array([[x_m], [y_m], [yaw_rad], [speed_mps]])


def test_weights_sum_to_one():
    weights = _controller()._compute_weights(np.array([3.0, 10.0, 1.0, 7.5]))
    assert weights.sum() == pytest.approx(1.0)


def test_lowest_cost_gets_the_largest_weight():
    weights = _controller()._compute_weights(np.array([3.0, 10.0, 1.0, 7.5]))
    assert np.argmax(weights) == 2
    assert weights[2] > weights[0] > weights[3] > weights[1]


def test_equal_costs_give_equal_weights():
    weights = _controller()._compute_weights(np.full(5, 42.0))
    assert weights == pytest.approx(np.full(5, 0.2))


def test_weights_follow_the_exponential_of_the_cost_gap():
    # a gap of one lambda between two samples makes the weights differ by a factor of e
    controller = _controller(param_lambda=50.0)
    weights = controller._compute_weights(np.array([0.0, 50.0]))
    assert weights[1] / weights[0] == pytest.approx(np.exp(-1.0))


def test_weights_do_not_change_when_every_cost_is_shifted_even_by_a_huge_value():
    controller = _controller()
    costs = np.array([3.0, 10.0, 1.0, 7.5])
    assert controller._compute_weights(costs + 1.0e5) == pytest.approx(controller._compute_weights(costs))


def test_small_lambda_picks_only_the_best_sample():
    weights = _controller(param_lambda=0.01)._compute_weights(np.array([5.0, 2.0, 9.0]))
    assert weights == pytest.approx([0.0, 1.0, 0.0])


def test_control_inside_the_limits_is_kept():
    controller = _controller(max_steer_abs=0.5, max_accel_abs=2.0)
    assert controller._g(np.array([0.3, -1.5])) == pytest.approx([0.3, -1.5])


def test_control_outside_the_limits_is_clamped_to_the_limits():
    controller = _controller(max_steer_abs=0.5, max_accel_abs=2.0)
    assert controller._g(np.array([1.2, 9.0])) == pytest.approx([0.5, 2.0])
    assert controller._g(np.array([-1.2, -9.0])) == pytest.approx([-0.5, -2.0])


def test_moving_average_with_window_below_2_returns_input_unchanged():
    xx = np.array([[1.0, 4.0], [2.0, 5.0], [9.0, 6.0]])
    controller = _controller()
    assert controller._moving_average_filter(xx, 0) is xx
    assert controller._moving_average_filter(xx, 1) is xx


@pytest.mark.parametrize("window_size", [2, 3, 4, 5, 6])
def test_moving_average_keeps_a_constant_signal_constant_including_the_ends(window_size: int):
    xx = np.column_stack([np.full(8, 1.0), np.full(8, -3.0)])
    smoothed = _controller()._moving_average_filter(xx, window_size)
    assert smoothed == pytest.approx(xx)


def test_moving_average_averages_neighbours_and_only_available_samples_at_the_ends():
    xx = np.arange(8.0).reshape(-1, 1)
    smoothed = _controller()._moving_average_filter(xx, 3)
    # a straight ramp stays the same inside, the ends average the two samples they have
    assert smoothed[:, 0] == pytest.approx([0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 6.5])


def test_moving_average_smooths_each_column_independently():
    xx = np.column_stack([np.zeros(6), np.array([0.0, 0.0, 6.0, 0.0, 0.0, 0.0])])
    smoothed = _controller()._moving_average_filter(xx, 3)
    assert smoothed[:, 0] == pytest.approx(np.zeros(6))
    assert smoothed[:, 1] == pytest.approx([0.0, 2.0, 2.0, 2.0, 0.0, 0.0])


def test_without_course_the_nearest_waypoint_is_zero():
    assert _controller()._get_nearest_waypoint(3.0, 4.0) == (0.0, 0.0, 0.0, 0.0)


def test_nearest_waypoint_is_read_from_the_course():
    controller = _controller(course=_FakeCourse(1.0, 2.0, 0.3, 4.0))
    assert controller._get_nearest_waypoint(9.0, 9.0) == (1.0, 2.0, 0.3, 4.0)


def test_stage_cost_is_zero_on_the_reference():
    controller = _controller(course=_FakeCourse(1.0, 2.0, 0.3, 4.0))
    assert controller._c(_state_column(1.0, 2.0, 0.3, 4.0)) == pytest.approx(0.0)
    assert controller._phi(_state_column(1.0, 2.0, 0.3, 4.0)) == pytest.approx(0.0)


# each cost is checked with its own weights, and the other cost's weights set far apart,
# so reading the wrong list of weights fails too
COSTS = [
    pytest.param("_c", "stage_cost_weight", "terminal_cost_weight", id="stage"),
    pytest.param("_phi", "terminal_cost_weight", "stage_cost_weight", id="terminal"),
]


@pytest.mark.parametrize(("cost_name", "weight_name", "other_weight_name"), COSTS)
def test_cost_weights_each_error_by_its_own_weight(cost_name: str, weight_name: str, other_weight_name: str):
    controller = _controller(course=_FakeCourse(0.0, 0.0, 0.0, 0.0),
                             **{weight_name: [1.0, 2.0, 3.0, 4.0], other_weight_name: [100.0] * 4})
    cost = getattr(controller, cost_name)
    assert cost(_state_column(2.0, 0.0, 0.0, 0.0)) == pytest.approx(1.0 * 2.0 ** 2)
    assert cost(_state_column(0.0, 2.0, 0.0, 0.0)) == pytest.approx(2.0 * 2.0 ** 2)
    assert cost(_state_column(0.0, 0.0, 0.5, 0.0)) == pytest.approx(3.0 * 0.5 ** 2)
    assert cost(_state_column(0.0, 0.0, 0.0, 2.0)) == pytest.approx(4.0 * 2.0 ** 2)


@pytest.mark.parametrize(("cost_name", "weight_name", "other_weight_name"), COSTS)
def test_cost_measures_the_yaw_error_across_the_pi_boundary(cost_name: str, weight_name: str,
                                                            other_weight_name: str):
    # yaw 3.0 and -3.0 differ by 2 * pi - 6, not by 6
    controller = _controller(course=_FakeCourse(0.0, 0.0, -3.0, 0.0),
                             **{weight_name: [0.0, 0.0, 1.0, 0.0], other_weight_name: [100.0] * 4})
    cost = getattr(controller, cost_name)
    assert cost(_state_column(0.0, 0.0, 3.0, 0.0)) == pytest.approx((2.0 * np.pi - 6.0) ** 2)


def test_state_transition_drives_straight_at_zero_steer():
    controller = _controller(delta_t=0.1)
    next_state = controller._F(_state_column(0.0, 0.0, 0.0, 5.0), np.array([0.0, 0.0]))
    assert next_state[0, 0] == pytest.approx(0.5)
    assert next_state[1, 0] == pytest.approx(0.0)
    assert next_state[2, 0] == pytest.approx(0.0)


def test_state_transition_turns_by_bicycle_model_yaw_rate():
    controller = _controller(delta_t=0.1)
    steer_rad = 0.2
    next_state = controller._F(_state_column(0.0, 0.0, 0.0, 5.0), np.array([steer_rad, 0.0]))
    assert next_state[2, 0] == pytest.approx(5.0 / WHEEL_BASE_M * np.tan(steer_rad) * 0.1)


def test_state_transition_does_not_turn_when_standing_still():
    controller = _controller(delta_t=0.1)
    next_state = controller._F(_state_column(0.0, 0.0, 0.0, 0.0), np.array([0.4, 0.0]))
    assert next_state[2, 0] == pytest.approx(0.0)


def test_state_transition_accelerates_by_the_accel_input():
    controller = _controller(delta_t=0.1)
    next_state = controller._F(_state_column(0.0, 0.0, 0.0, 5.0), np.array([0.0, 2.0]))
    assert next_state[3, 0] == pytest.approx(5.2)
