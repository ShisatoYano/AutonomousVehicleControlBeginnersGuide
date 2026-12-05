"""
Unit test of cubic_spline.py

Author: Utkarsh Bhangale, Mugunth007
GitHub: https://github.com/kragent66-glitch
"""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/cubic_spline_course")
from cubic_spline import CubicSpline


def test_position_at_all_points():
    spline = CubicSpline([0, 1, 2, 3], [0, 1, 0, 1])

    assert spline.calculate_position(0) == pytest.approx(0.0)
    assert spline.calculate_position(1) == pytest.approx(1.0)
    assert spline.calculate_position(2) == pytest.approx(0.0)
    assert spline.calculate_position(3) == pytest.approx(1.0)


def test_derivatives_at_last_point():
    # The last point reuses the last segment, so its derivative is the left-hand one
    spline = CubicSpline([0, 1, 2, 3], [0, 1, 0, 1])

    dy = spline.calculate_first_derivative(3)
    ddy = spline.calculate_second_derivative(3)

    assert dy is not None and math.isfinite(dy)
    assert ddy is not None and math.isfinite(ddy)


def test_position_outside_range():
    spline = CubicSpline([0, 1, 2, 3], [0, 1, 0, 1])

    assert spline.calculate_position(-0.5) is None
    assert spline.calculate_position(3.5) is None


def test_repeated_x_points_raise_value_error():
    # Equal x points give a zero interval, which would divide by zero in the coefficients
    with pytest.raises(ValueError, match="strictly ascending"):
        CubicSpline([0.0, 1.0, 1.0, 2.0], [0.0, 1.0, 1.0, 0.0])


def test_invalid_x_points_order_raises():
    with pytest.raises(ValueError):
        CubicSpline([0.0, 2.0, 1.0], [0.0, 1.0, 2.0])


def test_calculate_position_passes_through_points():
    x = [0.0, 1.0, 2.0, 3.0]
    y = [1.0, 3.0, 2.0, 4.0]
    spline = CubicSpline(x, y)

    # Check that each given point matches
    for xi, yi in zip(x, y):
        pos = spline.calculate_position(xi)
        assert pos is not None
        assert np.isclose(pos, yi)


def test_out_of_bounds_returns_none():
    spline = CubicSpline([0.0, 1.0, 2.0], [0.0, 1.0, 0.0])
    assert spline.calculate_position(-1.0) is None
    assert spline.calculate_position(3.0) is None
    assert spline.calculate_first_derivative(-1.0) is None
    assert spline.calculate_second_derivative(-1.0) is None


def test_derivatives_smooth_at_joints():
    x = [0.0, 1.0, 2.0, 3.0]
    y = [0.0, 1.0, 0.0, 1.0]
    spline = CubicSpline(x, y)
    eps = 1e-6

    # At each inner joint, first and second derivatives from left and right segment must agree
    for i in range(1, len(x) - 1):
        joint_x = x[i]
        dy_left = spline.calculate_first_derivative(joint_x - eps)
        dy_right = spline.calculate_first_derivative(joint_x + eps)
        assert np.isclose(dy_left, dy_right, atol=1e-4)

        ddy_left = spline.calculate_second_derivative(joint_x - eps)
        ddy_right = spline.calculate_second_derivative(joint_x + eps)
        assert np.isclose(ddy_left, ddy_right, atol=1e-4)


def test_straight_line_derivatives():
    # Points on y = 2.0 * x + 1.0
    x = [0.0, 1.0, 2.0, 3.0]
    y = [1.0, 3.0, 5.0, 7.0]
    spline = CubicSpline(x, y)

    # In a straight line, second derivative is 0 and first derivative equals slope everywhere
    for eval_x in [0.0, 0.5, 1.0, 1.5, 2.0]:
        dy = spline.calculate_first_derivative(eval_x)
        ddy = spline.calculate_second_derivative(eval_x)
        assert dy is not None and np.isclose(dy, 2.0, atol=1e-6)
        assert ddy is not None and np.isclose(ddy, 0.0, atol=1e-6)
