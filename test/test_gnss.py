"""
test_gnss.py

Unit test of the GNSS sensor observation model and noise generation

Author: vasco-branco06
"""

import sys
from pathlib import Path

import numpy as np
import pytest

SRC_DIR = str(Path(__file__).absolute().parent) + "/../src"
sys.path.append(SRC_DIR + "/components/sensors/gnss")
sys.path.append(SRC_DIR + "/components/state")
from gnss import Gnss
from state import State

SAMPLES_NUM = 10000
TOLERANCE = 0.05 # 5[%] of the expected standard deviation


def test_gnss_without_noise_returns_true_position() -> None:
    """
    GNSS without noise observes only the true x and y position of the vehicle
    """

    gnss = Gnss(x_noise_std=0.0, y_noise_std=0.0)
    state = State(x_m=3.0, y_m=-2.0, yaw_rad=1.0, speed_mps=5.0)
    gnss.update(state)

    assert gnss.get_xy_pos().tolist() == [[3.0], [-2.0]]


def test_gnss_noise_standard_deviation_in_each_axis() -> None:
    """
    GNSS noise in x and y has the standard deviation given to the constructor
    for each axis, not swapped between them
    """

    np.random.seed(0)

    gnss = Gnss(x_noise_std=0.5, y_noise_std=2.0)
    state = State(x_m=3.0, y_m=-2.0)
    for _ in range(SAMPLES_NUM): gnss.update(state)

    assert np.std(gnss.x_history) == pytest.approx(0.5, rel=TOLERANCE)
    assert np.std(gnss.y_history) == pytest.approx(2.0, rel=TOLERANCE)
