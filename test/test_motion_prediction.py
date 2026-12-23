"""
Unit tests of CV and CTRV motion prediction

Author: Lenin Mookiah
"""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/prediction"
)
from motion_prediction import predict_ctrv, predict_cv


def test_cv_values_match_hand_calculation() -> None:
    predicted_x_m, predicted_y_m = predict_cv(
        x_m=1.0,
        y_m=2.0,
        yaw_rad=np.pi / 2.0,
        speed_mps=3.0,
        horizon_s=2.0,
        step_s=1.0,
    )

    assert np.allclose(predicted_x_m, [1.0, 1.0])
    assert np.allclose(predicted_y_m, [5.0, 8.0])


def test_ctrv_with_zero_yaw_rate_equals_cv() -> None:
    cv_x_m, cv_y_m = predict_cv(1.0, -2.0, 0.4, 5.0, 3.0, 0.5)
    ctrv_x_m, ctrv_y_m = predict_ctrv(1.0, -2.0, 0.4, 5.0, 0.0, 3.0, 0.5)

    assert np.array_equal(ctrv_x_m, cv_x_m)
    assert np.array_equal(ctrv_y_m, cv_y_m)


def test_ctrv_with_nonzero_yaw_rate_stays_on_circle() -> None:
    x_m = 2.0
    y_m = -1.0
    yaw_rad = 0.3
    speed_mps = 6.0
    yaw_rate_rps = 0.4
    predicted_x_m, predicted_y_m = predict_ctrv(
        x_m,
        y_m,
        yaw_rad,
        speed_mps,
        yaw_rate_rps,
        4.0,
        0.2,
    )
    radius_m = speed_mps / yaw_rate_rps
    center_x_m = x_m - radius_m * np.sin(yaw_rad)
    center_y_m = y_m + radius_m * np.cos(yaw_rad)

    distances_m = np.hypot(
        predicted_x_m - center_x_m,
        predicted_y_m - center_y_m,
    )
    assert np.allclose(distances_m, radius_m)


def test_ctrv_with_tiny_yaw_rate_matches_cv() -> None:
    cv_x_m, cv_y_m = predict_cv(3.0, 4.0, -0.2, 7.0, 3.0, 0.1)
    ctrv_x_m, ctrv_y_m = predict_ctrv(
        3.0,
        4.0,
        -0.2,
        7.0,
        1.0e-9,
        3.0,
        0.1,
    )

    assert np.allclose(ctrv_x_m, cv_x_m)
    assert np.allclose(ctrv_y_m, cv_y_m)


@pytest.mark.parametrize(
    ("horizon_s", "step_s"),
    [
        (0.0, 0.1),
        (-1.0, 0.1),
        (1.0, 0.0),
        (1.0, -0.1),
        (1.0, 2.0),
    ],
)
def test_invalid_time_arguments_raise_value_error(
    horizon_s: float,
    step_s: float,
) -> None:
    with pytest.raises(ValueError):
        predict_cv(0.0, 0.0, 0.0, 1.0, horizon_s, step_s)
    with pytest.raises(ValueError):
        predict_ctrv(0.0, 0.0, 0.0, 1.0, 0.2, horizon_s, step_s)


@pytest.mark.parametrize("step_s", [0.4, 0.6])
def test_non_multiple_horizon_and_step_raise_value_error(step_s: float) -> None:
    with pytest.raises(ValueError, match="must divide horizon_s"):
        predict_cv(0.0, 0.0, 0.0, 1.0, 1.0, step_s)
    with pytest.raises(ValueError, match="must divide horizon_s"):
        predict_ctrv(0.0, 0.0, 0.0, 1.0, 0.2, 1.0, step_s)


@pytest.mark.parametrize(
    ("horizon_s", "step_s"),
    [
        (np.inf, 0.1),
        (-np.inf, 0.1),
        (np.nan, 0.1),
        (1.0, np.inf),
        (1.0, -np.inf),
        (1.0, np.nan),
    ],
)
def test_non_finite_time_arguments_raise_value_error(
    horizon_s: float,
    step_s: float,
) -> None:
    with pytest.raises(ValueError, match="must be finite"):
        predict_cv(0.0, 0.0, 0.0, 1.0, horizon_s, step_s)
    with pytest.raises(ValueError, match="must be finite"):
        predict_ctrv(0.0, 0.0, 0.0, 1.0, 0.2, horizon_s, step_s)


def test_cv_uses_thirty_steps_and_ends_at_three_seconds() -> None:
    predicted_x_m, predicted_y_m = predict_cv(
        x_m=0.0,
        y_m=-3.0,
        yaw_rad=0.0,
        speed_mps=1.0,
        horizon_s=3.0,
        step_s=0.1,
    )

    assert predicted_x_m.shape == (30,)
    assert predicted_y_m.shape == (30,)
    assert predicted_x_m[-1] == 3.0


def test_step_with_rounding_above_horizon_returns_one_prediction() -> None:
    predicted_x_m, predicted_y_m = predict_cv(
        x_m=0.0,
        y_m=0.0,
        yaw_rad=0.0,
        speed_mps=1.0,
        horizon_s=0.3,
        step_s=0.1 + 0.2,
    )

    assert predicted_x_m.shape == (1,)
    assert predicted_y_m.shape == (1,)


def test_output_times_exclude_current_position() -> None:
    predicted_x_m, predicted_y_m = predict_cv(
        x_m=10.0,
        y_m=-3.0,
        yaw_rad=0.0,
        speed_mps=2.0,
        horizon_s=2.0,
        step_s=0.5,
    )

    assert predicted_x_m.shape == (4,)
    assert predicted_y_m.shape == (4,)
    assert predicted_x_m[0] == pytest.approx(11.0)
    assert predicted_x_m[-1] == pytest.approx(14.0)
    assert np.all(predicted_y_m == -3.0)
