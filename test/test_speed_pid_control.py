"""
test_speed_pid_control.py

Test of the PID and feedforward speed control simulation

Author: Lenin Mookiah
"""

from pathlib import Path
from math import sin
import sys

import pytest


SIMULATION_DIR = (
    Path(__file__).absolute().parent
    / "../src/simulations/path_tracking/speed_pid_control"
)
sys.path.append(str(SIMULATION_DIR))

import speed_pid_control


@pytest.mark.parametrize("tau_s", [0.5, 1.0])
def test_simulation_shows_integral_and_feedforward_benefits(
    tau_s: float,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(speed_pid_control, "show_plot", False)

    results = speed_pid_control.main(tau_s=tau_s)

    expected_p_error_mps = (
        speed_pid_control.GRAVITY_MPS2
        * sin(speed_pid_control.SLOPE_RAD)
        / speed_pid_control.KP
    )
    assert results["P"].slope_steady_error_mps == pytest.approx(
        expected_p_error_mps, rel=0.1
    )
    for name in ("PI", "PID", "PID + feedforward"):
        assert results[name].slope_steady_error_mps < 0.05
    for result in results.values():
        assert result.time_s == [
            index * speed_pid_control.TIME_STEP_S
            for index in range(len(result.time_s))
        ]
        assert result.max_command_mps2 < 3.0
        assert abs(result.error_mps[-1]) < 0.05
    assert (
        results["PID + feedforward"].slope_transient_error_mps
        < results["PID"].slope_transient_error_mps * 0.6
    )
