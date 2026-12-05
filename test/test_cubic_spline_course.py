"""
Unit test of cubic_spline_course.py
"""

import sys
from pathlib import Path

import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/cubic_spline_course")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")

from cubic_spline_course import CubicSplineCourse
from state import State


def test_course_points_stored_as_numpy_arrays():
    course = CubicSplineCourse([0.0, 10.0, 25.0], [0.0, 4.0, -5.0], 20.0)

    assert isinstance(course.x_array, np.ndarray)
    assert isinstance(course.y_array, np.ndarray)
    assert len(course.x_array) == len(course.y_array) == course.length()


def test_search_nearest_point_index_matches_exact_euclidean_minimum():
    course = CubicSplineCourse([0.0, 10.0, 25.0, 40.0, 50.0], [0.0, 4.0, -12.0, 20.0, -13.0], 20.0)

    for x_m, y_m in [(0.0, 0.0), (12.0, 1.0), (30.0, 5.0), (50.0, -13.0)]:
        state = State(x_m=x_m, y_m=y_m)
        expected = min(
            range(course.length()),
            key=lambda i: np.hypot(x_m - course.x_array[i], y_m - course.y_array[i]),
        )
        assert course.search_nearest_point_index(state) == expected


def test_search_nearest_point_index_works_for_subclass_skipping_init():
    class ListBackedCourse(CubicSplineCourse):
        def __init__(self):
            self.x_array = [0.0, 3.0, 6.0, 10.0]
            self.y_array = [0.0, 1.0, 4.0, 0.0]

    course = ListBackedCourse()
    assert course.search_nearest_point_index(State(x_m=5.8, y_m=3.9)) == 2
    assert isinstance(course.x_array, np.ndarray)
    assert isinstance(course.y_array, np.ndarray)
    assert course.search_nearest_point_index(State(x_m=9.9, y_m=0.1)) == 3
