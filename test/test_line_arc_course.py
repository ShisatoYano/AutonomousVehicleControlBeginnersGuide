"""
Unit test of line_arc_course.py and course_curvature_plot.py

Author: Pham Tran Gia Hung
"""

import matplotlib as mpl
mpl.use("Agg")
from math import pi
from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/line_arc_course")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/course/course_curvature_plot")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/state")
from line_arc_course import LineArcCourse
from course_curvature_plot import distance_along, plot_course_and_curvature
from state import State


def _l_course() -> LineArcCourse:
    # 10m line, then a left quarter turn of radius 5m
    return LineArcCourse([(10.0, 0.0), (5.0 * pi / 2.0, 0.2)], target_speed_kmph=36, resolution=0.01)


def test_line_then_arc_geometry():
    course = _l_course()
    x, y, yaw = LineArcCourse._pose_along(10.0, 0.0, 0.0, 0.2, 5.0 * pi / 2.0)
    assert (x, y, yaw) == pytest.approx((15.0, 5.0, pi / 2.0))
    assert course.point_x_m(-1) == pytest.approx(15.0, abs=0.01)
    assert course.point_y_m(-1) == pytest.approx(5.0, abs=0.01)
    assert course.point_yaw_rad(-1) == pytest.approx(pi / 2.0, abs=0.01)


def test_right_turn_and_start_pose():
    x, y, yaw = LineArcCourse._pose_along(1.0, 2.0, pi / 2.0, -0.5, 2.0 * pi / 2.0)
    assert (x, y, yaw) == pytest.approx((3.0, 4.0, 0.0))


def test_curvature_jumps_only_at_the_joint():
    course = _l_course()
    assert course.joint_s_array == [10.0]
    curvature = np.array(course.curvature_array)
    s = course.distance_array()
    assert set(curvature[s < 10.0]) == {0.0}
    assert set(curvature[s >= 10.0]) == {0.2}


def test_distance_along_matches_course_distance():
    course = _l_course()
    assert distance_along(course.x_array, course.y_array) == pytest.approx(course.distance_array(), abs=1e-3)


def test_speed_and_interface():
    course = _l_course()
    assert course.max_speed_mps() == pytest.approx(10.0)
    assert course.point_speed_mps(0) == pytest.approx(10.0)
    assert course.point_speed_mps(-1) == 0.0
    assert course.length() == len(course.x_array)

    state = State(x_m=15.0, y_m=5.0, yaw_rad=pi / 2.0)
    index = course.search_nearest_point_index(state)
    assert course.point_curvature(index) == 0.2
    error_lon_m, error_lat_m, error_yaw_rad = course.calculate_lonlat_error(state, index)
    assert (error_lon_m, error_lat_m, error_yaw_rad) == pytest.approx((0.0, 0.0, 0.0), abs=0.01)


def test_plot_course_and_curvature():
    course = _l_course()
    fig = plot_course_and_curvature(course, "L course", course.joint_s_array)
    ax_xy, ax_k = fig.axes
    assert len(ax_k.lines) == 2  # curvature and the joint
    assert ax_xy.lines[1].get_xdata()[0] == pytest.approx(10.0, abs=0.01)
