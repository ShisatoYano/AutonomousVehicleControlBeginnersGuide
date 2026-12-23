"""
Unit test of UnscentedKalmanFilterLocalizer

Author: Lenin Mookiah
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/components/localization/kalman_filter"
)
from unscented_kalman_filter_localizer import UnscentedKalmanFilterLocalizer
from state import State


def _state_and_covariance() -> tuple[np.ndarray, np.ndarray]:
    """Return a 4x1 state and a 4x4 covariance matrix."""
    state = np.array([[2.0], [-1.0], [0.3], [4.0]])
    covariance_root = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.4, 1.2, 0.0, 0.0],
            [-0.2, 0.3, 0.8, 0.0],
            [0.1, -0.4, 0.2, 0.6],
        ]
    )
    covariance = covariance_root @ covariance_root.T
    return state, covariance


def test_state_weights_add_up_to_one() -> None:
    localizer = UnscentedKalmanFilterLocalizer()

    # Default alpha gives large weights, so allow their small cancellation error.
    np.testing.assert_allclose(
        np.sum(localizer.STATE_WEIGHTS), 1.0, rtol=0, atol=1e-9
    )


def test_center_covariance_weight_includes_scaled_transform_correction() -> None:
    alpha = 0.4
    beta = 2.3
    localizer = UnscentedKalmanFilterLocalizer(alpha=alpha, beta=beta)

    expected = localizer.STATE_WEIGHTS[0, 0] + 1 - alpha**2 + beta

    np.testing.assert_allclose(
        localizer.COV_WEIGHTS[0, 0], expected, rtol=0, atol=1e-12
    )


def test_generate_sigma_points_returns_nine_points_centered_on_state() -> None:
    localizer = UnscentedKalmanFilterLocalizer()
    state, covariance = _state_and_covariance()

    sigma_points = localizer._generate_sigma_points(state, covariance)

    assert sigma_points.shape == (4, 9)
    np.testing.assert_array_equal(sigma_points[:, :1], state)


def test_sigma_points_weighted_mean_equals_state() -> None:
    localizer = UnscentedKalmanFilterLocalizer()
    state, covariance = _state_and_covariance()
    sigma_points = localizer._generate_sigma_points(state, covariance)

    weighted_mean = (localizer.STATE_WEIGHTS @ sigma_points.T).T

    np.testing.assert_allclose(weighted_mean, state, rtol=1e-9, atol=1e-9)


def test_sigma_points_weighted_covariance_equals_input_covariance() -> None:
    localizer = UnscentedKalmanFilterLocalizer()
    state, covariance = _state_and_covariance()
    sigma_points = localizer._generate_sigma_points(state, covariance)
    differences = sigma_points - state

    weighted_covariance = (
        differences * localizer.COV_WEIGHTS
    ) @ differences.T

    np.testing.assert_allclose(
        weighted_covariance, covariance, rtol=1e-9, atol=1e-9
    )


def test_larger_input_noise_increases_predicted_covariance(
        monkeypatch: pytest.MonkeyPatch) -> None:
    # Draw no noise sample, so only the noise settings differ between the runs.
    monkeypatch.setattr(np.random, "randn", lambda *shape: np.zeros(shape))
    yaw_rad, time_s = 0.3, 0.1
    state = State(x_m=2.0, y_m=-1.0, yaw_rad=yaw_rad, speed_mps=4.0)
    gnss = np.zeros((2, 1))

    covariances = []
    for accel_noise, yaw_rate_noise in [(0.0, 0.0), (2.0, 100.0)]:
        # A huge observation noise makes the update ignore GNSS,
        # so cov_mat stays equal to the predicted covariance.
        localizer = UnscentedKalmanFilterLocalizer(
            accel_noise=accel_noise, yaw_rate_noise=yaw_rate_noise,
            obsrv_x_noise=1e6, obsrv_y_noise=1e6
        )
        localizer.update(state, 0.5, 0.1, time_s, gnss)
        covariances.append(localizer.cov_mat)

    # G Q G^T of the large noise, where G = df/du at the last yaw
    jacobian_g = np.array(
        [
            [np.cos(yaw_rad) * time_s**2 / 2, 0.0],
            [np.sin(yaw_rad) * time_s**2 / 2, 0.0],
            [0.0, time_s],
            [time_s, 0.0],
        ]
    )
    input_cov = np.diag([2.0, np.deg2rad(100.0)]) ** 2

    np.testing.assert_allclose(
        covariances[1] - covariances[0],
        jacobian_g @ input_cov @ jacobian_g.T,
        rtol=0, atol=1e-6
    )
