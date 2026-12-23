"""
test_pid_path_tracking.py

Test of path tracking simulation by PID steering control algorithm

Author: Lenin Mookiah
"""

from pathlib import Path
import sys

import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_tracking/pid_path_tracking")
import pid_path_tracking


# Measured values are 0.750498 m largest error and 0.011436 m end distance;
# use the same readable lane/end limits as the comparable controller tests.
MAX_LATERAL_ERROR_M = 1.5
MAX_DISTANCE_TO_END_M = 5.0


def test_simulation() -> None:
    pid_path_tracking.show_plot = False

    vehicle, course = pid_path_tracking.main()

    course_x_m, course_y_m = np.array(course.x_array), np.array(course.y_array)
    lateral_errors_m = [
        np.min(np.hypot(course_x_m - x_m, course_y_m - y_m))
        for x_m, y_m in zip(vehicle.state.x_history, vehicle.state.y_history)
    ]
    assert max(lateral_errors_m) < MAX_LATERAL_ERROR_M

    distance_to_end_m = np.hypot(
        vehicle.state.get_x_m() - course_x_m[-1],
        vehicle.state.get_y_m() - course_y_m[-1],
    )
    assert distance_to_end_m < MAX_DISTANCE_TO_END_M
    assert vehicle.state.get_speed_mps() == 0.0
