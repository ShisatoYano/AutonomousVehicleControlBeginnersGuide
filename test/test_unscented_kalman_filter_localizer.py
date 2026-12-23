"""
Unit test of UnscentedKalmanFilterLocalizer

Author: Lenin Mookiah
"""

import sys
from pathlib import Path

import numpy as np

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/components/localization/kalman_filter"
)
from unscented_kalman_filter_localizer import UnscentedKalmanFilterLocalizer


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
