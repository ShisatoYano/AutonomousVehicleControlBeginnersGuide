"""test_kalman_filter_1d_steps.py

Author: Zeyun DU
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(
    str(Path(__file__).resolve().parents[1] / "src/simulations/localization/kalman_filter_1d")
)
from kalman_filter_1d_pos import KalmanFilter1dPos
from kalman_filter_1d_pos_spd import KalmanFilter1dPosSpd, MotionModel, ObservationModel


def test_prediction_advances_position_and_adds_velocity_noise_to_variance() -> None:
    kf = KalmanFilter1dPos(
        interval_sec=0.5, input_velocity_ms=4, input_noise_variance=8, observation_noise_variance=3
    )

    # In half a second, 4 m/s adds 2 m and velocity noise adds 0.5² × 8 = 2 m².
    assert kf.predict_position(x_prev=1, u=4) == pytest.approx(3)
    assert kf.predict_variance(p_prev=1) == pytest.approx(3)


@pytest.mark.parametrize("noise, error_variance, gain", [(1, 100, 0.99), (9801, 9900, 0.01)])
def test_gain_decreases_as_observation_noise_increases(
    noise: float, error_variance: float, gain: float
) -> None:
    kf = KalmanFilter1dPos(
        interval_sec=1,
        input_velocity_ms=0,
        input_noise_variance=0,
        observation_noise_variance=noise,
    )

    variance = kf.calculate_obsrv_pred_err_var(p_pred=99)
    assert variance == pytest.approx(error_variance)
    assert kf.calculate_kalman_gain(99, variance) == pytest.approx(gain)


@pytest.mark.parametrize("observation, expected_position", [(7, 5), (-3, 0)])
def test_estimate_moves_halfway_to_observation_and_halves_predicted_variance(
    observation: float,
    expected_position: float,
) -> None:
    kf = KalmanFilter1dPos(
        interval_sec=0.5, input_velocity_ms=4, input_noise_variance=8, observation_noise_variance=3
    )

    # Predicted position and variance are both 3. Equal variances give gain 1/2.
    position, variance = kf.estimate_position(x_prev=1, p_prev=1, u=4, z=observation)
    assert position == pytest.approx(expected_position)
    assert variance == pytest.approx(1.5)


def test_observed_position_also_corrects_speed() -> None:
    kf = KalmanFilter1dPosSpd(MotionModel(1.0, 0.0), ObservationModel(2.0))

    # Predicted covariance is [[2, 1], [1, 1]], so the gain is [0.5, 0.25].
    state, covariance = kf.estimate_state(
        x_prev=np.zeros((2, 1)), p_prev=np.eye(2), u=np.zeros((1, 1)), z=np.array([[3.0]])
    )

    assert state == pytest.approx(np.array([[1.5], [0.75]]))
    assert covariance == pytest.approx(np.array([[1.0, 0.5], [0.5, 0.75]]))


def test_input_noise_adds_to_predicted_covariance() -> None:
    motion_model = MotionModel(interval_sec=0.5, input_noise_variance=64.0)

    # F = [[1, 0.5], [0, 1]], so the identity covariance becomes F × F^T = [[1.25, 0.5], [0.5, 1]].
    # G = [[0.5²/2], [0.5]] = [[0.125], [0.5]] turns acceleration into position and speed,
    # so the acceleration noise adds
    # G × 64 × G^T = 64 × [[0.015625, 0.0625], [0.0625, 0.25]] = [[1, 4], [4, 16]].
    assert motion_model.calculate_covariance(np.eye(2)) == pytest.approx(
        np.array([[2.25, 4.5], [4.5, 17.0]])
    )
