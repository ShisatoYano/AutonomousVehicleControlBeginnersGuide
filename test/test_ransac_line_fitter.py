"""
Test of line fitting component with RANSAC

Author: jay23606
"""

from pathlib import Path
import sys
import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/detection/ransac")
from ransac_line_fitter import RansacLineFitter, least_squares_line


def test_ransac_recovers_line_with_outliers():
    rng = np.random.default_rng(1)

    # 70 points near the line y = 0.5 x + 1 (with 1 cm noise) and 30 random outliers
    x_m = rng.uniform(-10.0, 10.0, 70)
    inlier_xy = np.vstack([x_m, 0.5 * x_m + 1.0 + rng.normal(0.0, 0.01, 70)])
    outlier_xy = rng.uniform(-10.0, 10.0, (2, 30))
    points_xy = np.hstack([inlier_xy, outlier_xy])

    # true line in the form a x + b y + c = 0 with a^2 + b^2 = 1
    norm = np.hypot(0.5, 1.0)
    true_line = np.array([-0.5 / norm, 1.0 / norm, -1.0 / norm])

    fitter = RansacLineFitter(distance_threshold_m=0.05, max_iterations=100, seed=0)
    line, inlier_mask = fitter.fit(points_xy)

    # the estimated line is close to the true line (the sign of the coefficients may differ)
    assert np.isclose(np.hypot(line[0], line[1]), 1.0)
    assert min(np.abs(line - true_line).max(), np.abs(line + true_line).max()) < 0.01
    assert np.count_nonzero(inlier_mask[:70]) >= 65
    assert np.count_nonzero(inlier_mask[70:]) <= 2

    # least squares with all points is pulled away by the outliers
    ls_line = least_squares_line(points_xy)
    assert np.isclose(np.hypot(ls_line[0], ls_line[1]), 1.0)
