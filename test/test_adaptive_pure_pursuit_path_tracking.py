"""
Test of path tracking simulation by Adaptive Pure Pursuit algorithm
"""

from pathlib import Path
import sys
import pytest

from path_tracking_checks import assert_course_tracked

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/simulations/path_tracking/adaptive_pure_pursuit_path_tracking"
)
import adaptive_pure_pursuit_path_tracking


# Half of a narrow 3 m lane, as in the Pure Pursuit and Stanley tests (measured: 0.88 m)
MAX_LATERAL_ERROR_M = 1.5
# The controller stops short of the last point by its look-ahead; about twice the measured 2.40 m
MAX_DISTANCE_TO_END_M = 5.0
# The simulation ends while the vehicle is still slowing down, just before it stops (measured: 0.17 m/s)
MAX_FINAL_SPEED_MPS = 0.5


def test_simulation():
    adaptive_pure_pursuit_path_tracking.show_plot = False

    vehicle, course = adaptive_pure_pursuit_path_tracking.main()

    assert_course_tracked(vehicle, course, MAX_LATERAL_ERROR_M, MAX_DISTANCE_TO_END_M, MAX_FINAL_SPEED_MPS)
