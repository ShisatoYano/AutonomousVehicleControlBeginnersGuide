"""
Test of RANSAC line fitting simulation

Author: Mohammed Shoaib Choudry
"""

from pathlib import Path
import sys
import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/perception/ransac_line_fitting")
import ransac_line_fitting


def test_simulation():
    """
    The RANSAC line lies on the front of the wall, and the least-squares line does not.
    0.3 m is the 0.2 m inlier threshold with a margin.
    """

    ransac_line_fitting.show_plot = False

    detector, obst_list = ransac_line_fitting.main()

    wall = obst_list.get_list()[0]
    wall_front_y_m = wall.state.get_y_m() - wall.width_m
    x_from_lidar_m = np.array([-8.0, 0.0, 8.0])

    def max_error_m(line):
        a, b, c = line
        return np.max(np.abs(-(a * x_from_lidar_m + c) / b - wall_front_y_m))

    assert max_error_m(detector.ransac_line) < 0.3
    assert max_error_m(detector.least_squares_line) > 0.3
