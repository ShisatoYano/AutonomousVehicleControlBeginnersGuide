"""
Test of Path tracking simulation by LQR(Linear Quadratic Regulator) algorithm

Author: Shisato Yano
"""

from pathlib import Path
import sys
import pytest

from path_tracking_checks import assert_course_tracked

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_tracking/lqr_path_tracking")
import lqr_path_tracking


# Half of a narrow 3 m lane; the largest error measured with this course is 0.91 m, when the vehicle stops past the end
MAX_LATERAL_ERROR_M = 1.5
# About twice the measured distance (0.91 m). Before the target speed was limited by the distance left, it was 4.06 m
MAX_DISTANCE_TO_END_M = 2.0


def test_simulation():
    lqr_path_tracking.show_plot = False

    vehicle, course = lqr_path_tracking.main()

    assert_course_tracked(vehicle, course, MAX_LATERAL_ERROR_M, MAX_DISTANCE_TO_END_M)
