"""
Unit test of cubic_spline_2d.py

Author: mrigankad
GitHub: https://github.com/mrigankad
"""

import math
import sys
from pathlib import Path

import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/cubic_spline_course")
from cubic_spline_2d import CubicSpline2D

# The distances between these points are 5 (3-4-5 triangle), 6 (vertical)
# and 10 (6-8-10 triangle), so s is 0, 5, 11, 21
X_POINTS = [0.0, 3.0, 3.0, 9.0]
Y_POINTS = [0.0, 4.0, 10.0, 18.0]
S_AT_POINTS = [0.0, 5.0, 11.0, 21.0]


def test_s_is_cumulative_distance_between_points():
    spline = CubicSpline2D(X_POINTS, Y_POINTS)

    assert spline.s == pytest.approx(S_AT_POINTS)


def test_interpolated_xy_goes_through_given_points():
    spline = CubicSpline2D(X_POINTS, Y_POINTS)

    for s, x, y in zip(S_AT_POINTS, X_POINTS, Y_POINTS):
        assert spline.calc_interpolated_xy(s) == pytest.approx((x, y))


# Right, up, two slopes and down-left, so every sign of dx and dy is covered
@pytest.mark.parametrize("dx, dy", [(1, 0), (0, 1), (3, 4), (-3, 4), (-1, -1)])
def test_straight_line_has_constant_yaw_and_zero_curvature(dx, dy):
    # Points on a line in the direction (dx, dy), not evenly spaced
    steps = [0, 1, 3, 4]
    spline = CubicSpline2D([dx * i for i in steps], [dy * i for i in steps])

    # Both ends, the inner points (0.25 and 0.75) and places between points
    for ratio in [0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0]:
        s = ratio * spline.s[-1]
        assert spline.calc_yaw_angle(s) == pytest.approx(math.atan2(dy, dx))
        assert spline.calc_curvature(s) == pytest.approx(0.0, abs=1e-9)
