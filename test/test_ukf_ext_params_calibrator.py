"""
Unit test of UkfExtParamsCalibrator's update step

Author: Mohammed Shoaib Choudry
"""

import sys
from math import asin
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/components/sensors/lidar")
sys.path.append(abs_dir_path + "/../src/components/common")
from ukf_ext_params_calibrator import UkfExtParamsCalibrator
from matrix_lib import hom_mat_33

# One update from a known state and covariance, with the default parameters.
# The covariance stays diagonal through the prediction (the motion model is the
# identity and the system noise is diagonal), so the test can make the sigma
# points with the square roots of the diagonal, independently of the class.
LAST_STATE = np.array([[0.5], [0.2], [0.05]])  # lon [m], lat [m], yaw [rad]
LAST_COV = np.diag([0.01, 0.01, 0.001])
VEHICLE_ODOM_TF = hom_mat_33(0.5, 0.0, np.deg2rad(5.0))  # one vehicle step

# The sensor's odometry for true parameters of (2.0 m, 0.5 m, 10 deg), so that
# the innovation isn't zero and the update moves the state
TRUE_TF = hom_mat_33(2.0, 0.5, np.deg2rad(10.0))
SENSOR_ODOM_TF = np.linalg.inv(TRUE_TF) @ VEHICLE_ODOM_TF @ TRUE_TF


def observation(state: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """Return the sensor's odometry (x, y, yaw) that the state predicts for VEHICLE_ODOM_TF."""
    state_tf = hom_mat_33(state[0, 0], state[1, 0], state[2, 0])
    sensor_tf = np.linalg.inv(state_tf) @ VEHICLE_ODOM_TF @ state_tf
    return np.array([[sensor_tf[0, 2]], [sensor_tf[1, 2]], [asin(sensor_tf[1, 0])]])


def expected_update(calibrator: UkfExtParamsCalibrator) -> tuple[
        npt.NDArray[np.float64], npt.NDArray[np.float64], npt.NDArray[np.float64]]:
    """
    Compute the UKF update by hand: the predicted observation, the innovation
    covariance and the cross covariance all come from the same sigma points of
    (pred_state, pred_cov). Return the Kalman gain (3x3), the updated state
    (3x1) and the updated covariance (3x3).
    """
    n = calibrator.DIM_NUM
    alpha, beta, kappa = calibrator.ALPHA, calibrator.BETA, calibrator.KAPPA
    lam = alpha**2 * (n + kappa) - n
    gamma = np.sqrt(n + lam)
    state_weights = np.full(2 * n + 1, 1.0 / (2 * (n + lam)))
    cov_weights = state_weights.copy()
    state_weights[0] = lam / (n + lam)
    cov_weights[0] = lam / (n + lam) + (1 - alpha**2 + beta)

    pred_state = LAST_STATE
    pred_cov = LAST_COV + calibrator.SYS_NOISE
    std = np.sqrt(np.diag(pred_cov))

    sigmas = [pred_state]
    sigmas += [pred_state + gamma * std[i] * np.eye(n)[:, i:i+1] for i in range(n)]
    sigmas += [pred_state - gamma * std[i] * np.eye(n)[:, i:i+1] for i in range(n)]
    obv_sigmas = [observation(sigma) for sigma in sigmas]

    pred_obv = sum(w * z for w, z in zip(state_weights, obv_sigmas))
    obv_cov = calibrator.OBV_NOISE + sum(w * (z - pred_obv) @ (z - pred_obv).T
                                         for w, z in zip(cov_weights, obv_sigmas))
    cross_cov = sum(w * (x - pred_state) @ (z - pred_obv).T
                    for w, x, z in zip(cov_weights, sigmas, obv_sigmas))

    gain = cross_cov @ np.linalg.inv(obv_cov)
    obv_vec = np.array([[SENSOR_ODOM_TF[0, 2]], [SENSOR_ODOM_TF[1, 2]], [asin(SENSOR_ODOM_TF[1, 0])]])
    state = pred_state + gain @ (obv_vec - pred_obv)
    cov = pred_cov - gain @ obv_cov @ gain.T
    return gain, state, cov


@pytest.fixture
def calibrator() -> UkfExtParamsCalibrator:
    calibrator = UkfExtParamsCalibrator()
    calibrator.state = LAST_STATE.copy()
    calibrator.cov = LAST_COV.copy()
    return calibrator


def test_hand_computed_gain_matches_the_example_of_the_issue(calibrator: UkfExtParamsCalibrator) -> None:
    # Checks the reference below: the issue gives K[0, 1] = 0.00697 and
    # K[1, 0] = -0.00697 for this example (0.00493 with the old cross covariance)
    gain, _, _ = expected_update(calibrator)

    assert gain[0, 1] == pytest.approx(0.00697, abs=1e-5)
    assert gain[1, 0] == pytest.approx(-0.00697, abs=1e-5)


def test_update_uses_the_cross_covariance_of_the_observation_sigma_points(
        calibrator: UkfExtParamsCalibrator) -> None:
    _, expected_state, expected_cov = expected_update(calibrator)

    calibrator.calibrate_extrinsic_params(SENSOR_ODOM_TF, VEHICLE_ODOM_TF)

    np.testing.assert_allclose(calibrator.state, expected_state, rtol=1e-6, atol=1e-9)
    np.testing.assert_allclose(calibrator.cov, expected_cov, rtol=1e-6, atol=1e-9)
