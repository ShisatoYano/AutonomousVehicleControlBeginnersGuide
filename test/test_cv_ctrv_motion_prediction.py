"""
Test of CV and CTRV motion prediction simulation

Author: Lenin Mookiah
"""

from pathlib import Path
import sys

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/simulations/perception/cv_ctrv_motion_prediction"
)
import cv_ctrv_motion_prediction


def test_simulation_reports_expected_model_winners_without_plot() -> None:
    cv_ctrv_motion_prediction.show_plot = False

    obstacles, errors = cv_ctrv_motion_prediction.main()

    assert len(obstacles) == 3
    assert errors["Straight"]["CV"][3.0] < 1.0e-10
    assert errors["Straight"]["CTRV"][3.0] < 1.0e-10
    assert (
        errors["Constant turn"]["CTRV"][3.0]
        < errors["Constant turn"]["CV"][3.0]
    )
    # State holds heading during each 0.1 s step, causing about 0.19 m error at 3 s.
    assert errors["Constant turn"]["CTRV"][3.0] < 0.3
    assert (
        errors["Stops turning"]["CTRV"][1.0]
        < errors["Stops turning"]["CV"][1.0]
    )
    assert (
        errors["Stops turning"]["CV"][3.0]
        < errors["Stops turning"]["CTRV"][3.0]
    )
