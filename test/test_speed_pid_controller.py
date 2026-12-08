"""
test_speed_pid_controller.py

Unit tests of SpeedPidController

Author: Lenin Mookiah
"""

from math import sin
from pathlib import Path
import sys

import pytest


CONTROLLER_DIR = (
    Path(__file__).absolute().parent / "../src/components/control/speed_pid"
)
sys.path.append(str(CONTROLLER_DIR))

from speed_pid_controller import GRAVITY_MPS2, SpeedPidController


def test_first_update_has_zero_derivative() -> None:
    controller = SpeedPidController(0.0, 0.0, 2.0, False)

    commanded_accel_mps2 = controller.update(5.0, 0.0, 3.0, 0.0, 0.1)

    assert commanded_accel_mps2 == 0.0


def test_feedforward_matches_target_acceleration_and_slope_by_hand() -> None:
    controller = SpeedPidController(0.0, 0.0, 0.0, True)
    slope_rad = 0.1

    commanded_accel_mps2 = controller.update(
        5.0, 0.4, 5.0, slope_rad, 0.2
    )

    assert commanded_accel_mps2 == pytest.approx(
        0.4 + GRAVITY_MPS2 * sin(slope_rad)
    )


def test_pi_removes_slope_error_that_p_keeps() -> None:
    slope_rad = 0.05
    time_s = 0.02
    target_speed_mps = 6.0
    controllers = {
        "P": SpeedPidController(1.0, 0.0, 0.0, False),
        "PI": SpeedPidController(1.0, 0.5, 0.0, False),
    }
    final_errors_mps: dict[str, float] = {}

    for name, controller in controllers.items():
        speed_mps = target_speed_mps
        for _ in range(1000):
            commanded_accel_mps2 = controller.update(
                target_speed_mps, 0.0, speed_mps, slope_rad, time_s
            )
            speed_mps += (
                commanded_accel_mps2 - GRAVITY_MPS2 * sin(slope_rad)
            ) * time_s
        final_errors_mps[name] = target_speed_mps - speed_mps

    expected_p_error_mps = GRAVITY_MPS2 * sin(slope_rad)
    assert final_errors_mps["P"] == pytest.approx(expected_p_error_mps, abs=0.01)
    assert abs(final_errors_mps["PI"]) < 0.01


@pytest.mark.parametrize(
    "kp, ki, kd",
    [(-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)],
)
def test_negative_gain_raises_value_error(
    kp: float, ki: float, kd: float
) -> None:
    with pytest.raises(ValueError):
        SpeedPidController(kp, ki, kd, False)


@pytest.mark.parametrize("time_s", [0.0, -0.1])
def test_non_positive_time_raises_value_error(time_s: float) -> None:
    controller = SpeedPidController(1.0, 0.0, 0.0, False)

    with pytest.raises(ValueError):
        controller.update(5.0, 0.0, 4.0, 0.0, time_s)
