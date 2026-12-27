"""
Test of 1 dimensional position estimation Simulation by Linear Kalman Filter

Author: Mohammed Shoaib Choudry
"""

from pathlib import Path
import sys
import numpy as np

from localization_checks import calculate_rmse

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/localization/kalman_filter_1d")
import kalman_filter_1d_pos


# A quarter of the LiDAR noise's standard deviation, 0.56 m; the filter's RMSE is 0.33 m
MAX_POSITION_RMSE_M = np.sqrt(kalman_filter_1d_pos.OBSERVATION_NOISE_VARIANCE) / 4


def test_simulation():
    kalman_filter_1d_pos.show_plot = False

    true_pos_list, est_pos_list = kalman_filter_1d_pos.main()

    assert calculate_rmse(est_pos_list, true_pos_list) < MAX_POSITION_RMSE_M
