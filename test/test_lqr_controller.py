"""
Unit test of LqrController's Riccati solution and control gain

Author: Pham Tran Gia Hung
"""

import numpy as np
import numpy.typing as npt
import pytest
import scipy.linalg as la
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/lqr")
from lqr_controller import LqrController

WHEEL_BASE_M = 2.5

# The iteration stops once one step changes X by under THRESHOLD (0.01), about
# 0.1 from the true solution here, so compare within 1% of the largest entry.
REL_TOL = 0.01


def _controller() -> LqrController:
    """
    An LqrController with only the wheel base it needs
    """
    return LqrController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M))


def _state_matrices(
    speed_mps: float, time_s: float
) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
    """
    The A and B that LqrController._calculate_control_input builds
    Return: A (5x5), B (5x2)
    """
    A = np.zeros((5, 5))
    A[0, 0] = 1.0
    A[0, 1] = time_s
    A[1, 2] = speed_mps
    A[2, 2] = 1.0
    A[2, 3] = time_s
    A[4, 4] = 1.0
    B = np.zeros((5, 2))
    B[3, 0] = speed_mps / WHEEL_BASE_M
    B[4, 1] = time_s
    return A, B


def _scipy_solution(
    controller: LqrController, A: npt.NDArray[np.float64], B: npt.NDArray[np.float64]
) -> npt.NDArray[np.float64]:
    """
    scipy's solution of the same discrete Riccati equation
    A: (5x5), B: (5x2)
    Return: X (5x5)
    """
    return la.solve_discrete_are(A, B, controller.WEIGHT_MAT_Q, controller.WEIGHT_MAT_R)


CASES = [(5.0, 0.1), (10.0, 0.1), (2.0, 0.05)]


@pytest.mark.parametrize(("speed_mps", "time_s"), CASES)
def test_riccati_solution_matches_scipy_solve_discrete_are(speed_mps, time_s):
    controller = _controller()
    A, B = _state_matrices(speed_mps, time_s)

    X = controller._solve_riccati_equation(A, B)
    expected = _scipy_solution(controller, A, B)

    assert np.abs(X - expected).max() < REL_TOL * np.abs(expected).max()


@pytest.mark.parametrize(("speed_mps", "time_s"), CASES)
def test_riccati_solution_is_symmetric_positive_definite(speed_mps, time_s):
    A, B = _state_matrices(speed_mps, time_s)

    X = _controller()._solve_riccati_equation(A, B)

    assert np.allclose(X, X.T)
    assert np.all(np.linalg.eigvalsh(X) > 0.0)


@pytest.mark.parametrize(("speed_mps", "time_s"), CASES)
def test_control_gain_matches_gain_from_scipy_solution(speed_mps, time_s):
    controller = _controller()
    A, B = _state_matrices(speed_mps, time_s)
    R = controller.WEIGHT_MAT_R

    gain = controller._calculate_control_gain(A, B)
    X = _scipy_solution(controller, A, B)
    expected = la.inv(B.T @ X @ B + R) @ (B.T @ X @ A)

    assert gain.shape == (2, 5)
    assert np.abs(gain - expected).max() < REL_TOL * np.abs(expected).max()


class _StraightCourse:
    """Straight x-axis course with zero curvature and a constant target speed."""

    x_array = np.array([0.0, 100.0])
    y_array = np.array([0.0, 0.0])

    def search_nearest_point_index(self, state):
        return 0

    def point_speed_mps(self, point_index):
        return 5.0

    def point_curvature(self, point_index):
        return 0.0

    def calculate_lonlat_error(self, state, point_index):
        return 0.0, state.get_y_m(), 0.0


def test_steering_angle_is_limited_to_max_steer_rad():
    """A large lateral offset must not leave delta outside MAX_STEER_RAD.

    Near +-pi/2 tan(delta) crosses its singularity, so an unlimited delta
    makes the yaw rate turn the vehicle away from the course (#557).
    """
    import sys as _sys
    from pathlib import Path as _Path

    _sys.path.append(str(_Path(__file__).absolute().parent) + "/../src/components/state")
    from state import State

    controller = LqrController(SimpleNamespace(wheel_base_m=WHEEL_BASE_M), _StraightCourse())
    controller.update(State(y_m=5.0, speed_mps=5.0), 0.05)

    assert abs(controller.get_target_steer_rad()) <= controller.MAX_STEER_RAD
    # The yaw rate keeps the steering angle's sign instead of flipping with tan().
    assert controller.get_target_steer_rad() * controller.get_target_yaw_rate_rps() > 0.0
