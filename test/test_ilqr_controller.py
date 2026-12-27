"""
Unit test of IlqrController

Author: Yuvraj Gupta
"""

import numpy as np
import pytest
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/ilqr")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/vehicle")
from ilqr_controller import IlqrController
from vehicle_specification import VehicleSpecification


def _controller():
    return IlqrController(VehicleSpecification())


def _straight_reference(ilqr, speed_mps=5.0):
    """Reference along the x axis at a constant speed, starting at the origin"""
    n = ilqr.HORIZON_STEPS + 1
    ref = np.zeros((n, 4))
    ref[:, 0] = speed_mps * ilqr.DT_SEC * np.arange(n)
    ref[:, 3] = speed_mps
    return ref


def test_jacobians_match_finite_differences():
    ilqr = _controller()
    z = np.array([1.0, 2.0, 0.7, 4.0])
    u = np.array([0.5, 0.2])
    A, B = ilqr._jacobians(z, u)

    eps = 1e-6
    A_num = np.column_stack([(ilqr._dynamics(z + eps * e, u) - ilqr._dynamics(z - eps * e, u)) / (2 * eps)
                             for e in np.eye(4)])
    B_num = np.column_stack([(ilqr._dynamics(z, u + eps * e) - ilqr._dynamics(z, u - eps * e)) / (2 * eps)
                             for e in np.eye(2)])

    assert A == pytest.approx(A_num, abs=1e-6)
    assert B == pytest.approx(B_num, abs=1e-6)


def test_state_error_wraps_yaw():
    ilqr = _controller()
    z = np.array([0.0, 0.0, np.deg2rad(179.0), 0.0])
    z_ref = np.array([0.0, 0.0, np.deg2rad(-179.0), 0.0])

    assert ilqr._state_error(z, z_ref)[2] == pytest.approx(np.deg2rad(-2.0))


def test_forward_pass_clamps_inputs_to_limits():
    ilqr = _controller()
    ilqr.reference_states = _straight_reference(ilqr)
    inputs = np.zeros((ilqr.HORIZON_STEPS, 2))
    states = ilqr._rollout(np.array([0.0, 0.0, 0.0, 5.0]), inputs)
    k_list = [np.array([100.0, -100.0])] * ilqr.HORIZON_STEPS
    gain_list = [np.zeros((2, 4))] * ilqr.HORIZON_STEPS

    _, new_inputs = ilqr._forward_pass(states, inputs, k_list, gain_list, 1.0)

    assert np.all(new_inputs[:, 0] == pytest.approx(ilqr.MAX_ACCEL_MPS2))
    assert np.all(new_inputs[:, 1] == pytest.approx(-ilqr.MAX_STEER_RAD))


def test_solve_reduces_cost_and_steers_back_to_the_path():
    ilqr = _controller()
    ilqr.reference_states = _straight_reference(ilqr)
    z0 = np.array([0.0, 1.0, 0.0, 5.0])  # 1 m left of the path, parallel to it
    zero_inputs = np.zeros((ilqr.HORIZON_STEPS, 2))
    initial_cost = ilqr._total_cost(ilqr._rollout(z0, zero_inputs), zero_inputs)

    ilqr._solve(z0)

    final_cost = ilqr._total_cost(ilqr.predicted_states, ilqr.input_sequence)
    assert final_cost < initial_cost
    assert ilqr.input_sequence[0, 1] < 0.0  # steers right, toward the path
    assert abs(ilqr.predicted_states[-1, 1]) < 1.0
