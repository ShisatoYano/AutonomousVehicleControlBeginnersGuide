"""
Test of CV and CTRV motion prediction simulation

Author: Lenin Mookiah
"""

from pathlib import Path
import sys

import matplotlib.pyplot as plt

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/simulations/perception/cv_ctrv_motion_prediction"
)
import cv_ctrv_motion_prediction


def test_ctrv_line_is_wider_and_lighter_than_overlapping_cv_line() -> None:
    _, axes = plt.subplots()
    scene = cv_ctrv_motion_prediction.MotionPredictionScene(
        cv_ctrv_motion_prediction.create_obstacles()
    )

    scene.draw(axes, [])

    # Each obstacle draws its outline, true path, CV prediction, then CTRV prediction.
    true_path, cv_line, ctrv_line = axes.lines[1:4]
    assert true_path.get_linewidth() == 1.0
    assert true_path.get_alpha() == 0.35
    assert cv_line.get_linestyle() == "--"
    assert cv_line.get_zorder() == 3
    assert ctrv_line.get_linewidth() == 3.0
    assert ctrv_line.get_alpha() == 0.4
    assert ctrv_line.get_zorder() == 2
    assert ctrv_line.get_linewidth() > cv_line.get_linewidth()

    legend_ctrv_line = axes.get_legend().get_lines()[1]
    assert legend_ctrv_line.get_linewidth() == 3.0
    assert legend_ctrv_line.get_alpha() == 0.4

    plt.close(axes.figure)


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
