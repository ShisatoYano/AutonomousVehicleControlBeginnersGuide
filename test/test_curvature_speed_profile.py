"""
Unit test of the speed profile computed from a course's curvature

Author: Akshaj V Nair
"""

from math import sqrt
from pathlib import Path
import sys

import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/speed_profile")
from curvature_speed_profile import curvature_speed_profile


MAX_SPEED_MPS = 10.0
MAX_LAT_ACCEL_MPS2 = 2.0
MAX_ACCEL_MPS2 = 1.0
POINT_INTERVAL_M = 0.1


def profile(curvatures: list[float], **kwargs: float | None) -> list[float]:
    return curvature_speed_profile(curvatures, POINT_INTERVAL_M, MAX_SPEED_MPS,
                                   MAX_LAT_ACCEL_MPS2, MAX_ACCEL_MPS2, **kwargs)


def curve_course() -> list[float]:
    # straight, a curve of 20 m radius, straight again
    return [0.0] * 500 + [0.05] * 300 + [0.0] * 500


def test_straight_course_keeps_max_speed():
    assert profile([0.0] * 200) == [MAX_SPEED_MPS] * 200


def test_speed_never_exceeds_lateral_acceleration_limit():
    curvatures = curve_course() + [-0.2] * 50 + [0.0] * 200
    for speed_mps, curvature in zip(profile(curvatures), curvatures):
        if curvature != 0.0:
            assert speed_mps <= sqrt(MAX_LAT_ACCEL_MPS2 / abs(curvature)) + 1e-9


def test_curve_speed_is_the_lateral_limit():
    speeds = profile(curve_course())
    assert speeds[650] == pytest.approx(sqrt(MAX_LAT_ACCEL_MPS2 / 0.05))


def test_speed_changes_within_acceleration_limit():
    speeds = profile(curve_course(), start_speed_mps=0.0, end_speed_mps=0.0)
    for previous_mps, current_mps in zip(speeds, speeds[1:]):
        assert abs(current_mps ** 2 - previous_mps ** 2) <= 2.0 * MAX_ACCEL_MPS2 * POINT_INTERVAL_M + 1e-9


def test_brakes_before_the_curve():
    speeds = profile(curve_course())
    curve_speed_mps = sqrt(MAX_LAT_ACCEL_MPS2 / 0.05)
    # just before the curve the speed is already lower than on the straight
    assert curve_speed_mps < speeds[490] < MAX_SPEED_MPS
    # far enough before the curve the vehicle drives at the maximum speed
    assert speeds[100] == MAX_SPEED_MPS


def test_start_and_end_speeds():
    speeds = profile([0.0] * 2000, start_speed_mps=0.0, end_speed_mps=0.0)
    assert speeds[0] == 0.0
    assert speeds[-1] == 0.0
    assert max(speeds) == MAX_SPEED_MPS


def test_empty_course():
    assert profile([]) == []
