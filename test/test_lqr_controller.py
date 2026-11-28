"""
Unit test of LqrController Riccati solution and control gain

Author: Shisato Yano
"""

import numpy as np
import scipy.linalg as la
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/lqr")
from lqr_controller import LqrController


# The iteration stops when the largest element change is below THRESHOLD = 0.01.
# For a contracting A (eigenvalues 0.5) the iteration error shrinks by about 0.25
# per step, so the remaining error is well under 0.01. A tolerance of 0.05 on X
# and 0.01 on K leaves margin while still failing for a wrong equation.
TOL_X = 0.05
TOL_K = 0.01


def _make_controller():
    return LqrController(SimpleNamespace(wheel_base_m=1.0))


def _make_system():
    # Stable 5 states, 2 inputs system with known A and B
    A = 0.5 * np.eye(5)
    A[0, 1] = 0.1
    B = np.zeros((5, 2))
    B[0, 0] = 1.0
    B[1, 1] = 1.0
    B[2, 0] = 0.5
    return A, B


def test_riccati_with_zero_dynamics_returns_weight_matrix_q():
    ctrl = _make_controller()
    A = np.zeros((5, 5))
    B = np.zeros((5, 2))

    X = ctrl._solve_riccati_equation(A, B)

    assert np.allclose(X, ctrl.WEIGHT_MAT_Q)


def test_riccati_without_input_matches_lyapunov_solution_q_over_0_75():
    ctrl = _make_controller()
    A = 0.5 * np.eye(5)
    B = np.zeros((5, 2))

    X = ctrl._solve_riccati_equation(A, B)

    # X = 0.25 X + I gives X = I / 0.75
    assert np.allclose(X, np.eye(5) / 0.75, atol=TOL_X)


def test_riccati_solution_matches_scipy_solve_discrete_are():
    ctrl = _make_controller()
    A, B = _make_system()

    X = ctrl._solve_riccati_equation(A, B)
    expected = la.solve_discrete_are(A, B, ctrl.WEIGHT_MAT_Q, ctrl.WEIGHT_MAT_R)

    assert np.allclose(X, expected, atol=TOL_X)


def test_control_gain_matches_gain_from_scipy_solution():
    ctrl = _make_controller()
    A, B = _make_system()
    Q, R = ctrl.WEIGHT_MAT_Q, ctrl.WEIGHT_MAT_R

    gain = ctrl._calculate_control_gain(A, B)

    X = la.solve_discrete_are(A, B, Q, R)
    expected = np.linalg.inv(B.T @ X @ B + R) @ B.T @ X @ A
    assert gain.shape == (2, 5)
    assert np.allclose(gain, expected, atol=TOL_K)
