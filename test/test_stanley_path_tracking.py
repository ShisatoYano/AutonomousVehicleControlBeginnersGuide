"""
Test of Path tracking simulation by Stanley steering control algorithm

Author: Shisato Yano
"""

from pathlib import Path
import sys
import pytest

from path_tracking_checks import assert_course_tracked

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_tracking/stanley_path_tracking")
import stanley_path_tracking


# Half of a narrow 3 m lane, about twice the largest error measured with this course
MAX_LATERAL_ERROR_M = 1.5
# The controller stops short of the last point by its look-ahead; about twice the measured distance
MAX_DISTANCE_TO_END_M = 5.0


def test_simulation():
    stanley_path_tracking.show_plot = False

    vehicle, course = stanley_path_tracking.main()

    assert_course_tracked(vehicle, course, MAX_LATERAL_ERROR_M, MAX_DISTANCE_TO_END_M)


def test_steering_angle_is_limited_to_max_steer_rad():
    """A large gain or lateral error must not push delta past MAX_STEER_RAD.

    Near +-pi/2 tan(delta) crosses its singularity, so an unlimited delta
    makes the yaw rate turn the vehicle away from the course (#557).
    """

    from types import SimpleNamespace
    from state import State
    from stanley_controller import StanleyController

    class StraightCourse:
        def search_nearest_point_index(self, state):
            return 0

        def point_speed_mps(self, point_index):
            return 5.0

        def calculate_lonlat_error(self, state, point_index):
            return 0.0, state.get_y_m(), state.get_yaw_rad()

    controller = StanleyController(SimpleNamespace(wheel_base_m=2.0), StraightCourse())
    # Large lateral and heading errors ask the law for delta = -2.067 rad (beyond -pi/2),
    # flipping the yaw rate positive if MAX_STEER_RAD were not applied.
    controller.update(State(y_m=50.0, yaw_rad=0.5, speed_mps=0.1), 0.1)

    assert abs(controller.get_target_steer_rad()) <= controller.MAX_STEER_RAD
    assert controller.get_target_yaw_rate_rps() < 0.0
