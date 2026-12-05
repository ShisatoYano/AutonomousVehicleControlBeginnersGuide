"""
Unit test of cubic_spline_course.py

Author: Hassan Rehman
"""

import sys
from pathlib import Path

import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/cubic_spline_course")
from cubic_spline_course import CubicSplineCourse


def test_short_course_slows_down_once():
    # 5 m course, fewer than 100 points: the speed must fall steadily to 0 at the end
    course = CubicSplineCourse([0.0, 2.5, 5.0], [0.0, 0.0, 0.0], 20)
    speeds = course.speed_array

    assert len(speeds) < 100
    assert speeds[0] > 0.0
    assert speeds[-1] == pytest.approx(0.0)
    for before, after in zip(speeds[:-1], speeds[1:]):
        assert after < before
    assert all(speed > 0.0 for speed in speeds[:-1])


def test_long_course_keeps_full_speed_before_deceleration():
    # 20 m course: the first points still run at the target speed (20 km/h)
    course = CubicSplineCourse([0.0, 10.0, 20.0], [0.0, 0.0, 0.0], 20)
    speeds = course.speed_array

    assert len(speeds) >= 100
    assert speeds[len(speeds) - 101] == pytest.approx(20 / 3.6)
    # the deceleration starts at index 100, 100 points before the end
    assert speeds[100] == pytest.approx(19.8 / 3.6)
    assert speeds[-1] == pytest.approx(0.0)
