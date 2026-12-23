"""
Test of Object Detection simulation by L-Shape Fitting algorithm

Author: Shisato Yano
"""

from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/perception/point_cloud_rectangle_fitting")
import point_cloud_rectangle_fitting


def test_simulation():
    """
    Each obstacle gets one rectangle, with its position, both sides and direction.
    2.5 m allows for a far corner seen at a flat angle, where the 2 deg between two
    LiDAR beams leaves about 1.5 m of a side without a point.
    """

    point_cloud_rectangle_fitting.show_plot = False

    detector, lidar, obst_list = point_cloud_rectangle_fitting.main()

    assert len(detector.latest_rectangles_list) == len(obst_list.get_list()) == 3
    for obstacle in obst_list.get_list():
        distances_m = [np.hypot(rectangle.center_x + lidar.get_global_x_m() - obstacle.state.get_x_m(),
                                rectangle.center_y + lidar.get_global_y_m() - obstacle.state.get_y_m())
                       for rectangle in detector.latest_rectangles_list]
        assert min(distances_m) < 2.5

        rectangle = detector.latest_rectangles_list[np.argmin(distances_m)]
        sides_x_m, sides_y_m = np.diff(rectangle.contour_x), np.diff(rectangle.contour_y)
        sides_m = np.sort(np.hypot(sides_x_m, sides_y_m)[:2])
        real_sides_m = 2.0 * np.sort([obstacle.length_m, obstacle.width_m])
        assert np.max(np.abs(sides_m - real_sides_m)) < 2.5

        longest = np.argmax(np.hypot(sides_x_m, sides_y_m))
        diff_yaw_rad = np.arctan2(sides_y_m[longest], sides_x_m[longest]) - obstacle.state.get_yaw_rad()
        # A square looks the same after a quarter turn, other rectangles after a half turn
        period_rad = np.pi / 2 if obstacle.length_m == obstacle.width_m else np.pi
        assert abs((diff_yaw_rad + period_rad / 2) % period_rad - period_rad / 2) < np.deg2rad(15)
