"""
line_arc_course.py

Author: Pham Tran Gia Hung
"""

# import path setting
import sys
from pathlib import Path
from math import sin, cos
import numpy as np
import numpy.typing as npt

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "course/cubic_spline_course")

# import component module
from cubic_spline_course import CubicSplineCourse


class LineArcCourse(CubicSplineCourse):
    """
    Course made of straight lines and circular arcs.
    Its curvature jumps where a line meets an arc.
    It subclasses CubicSplineCourse to reuse its course access and drawing
    methods, and only replaces how the course points are generated.
    """

    def __init__(self, segments: list[tuple[float, float]], target_speed_kmph: float,
                 start_x_m: float = 0.0, start_y_m: float = 0.0, start_yaw_rad: float = 0.0,
                 resolution: float = 0.1, color: str = 'r') -> None:
        """
        Constructor
        segments: List of (length[m], curvature[1/m]), curvature 0 for a straight line,
                  positive for a left turn and negative for a right turn
        target_speed_kmph: Target speed[km/h] driving on generated course
        start_x_m, start_y_m, start_yaw_rad: Pose where the course starts
        resolution: Distance[m] between 2 points
        color: Color of drawing course points
        """

        self.x_array, self.y_array = [], []
        self.yaw_array, self.curvature_array = [], []
        self.s_array = []
        self.joint_s_array = []

        x, y, yaw, s = start_x_m, start_y_m, start_yaw_rad, 0.0
        for length_m, curvature in segments:
            for ds in np.arange(0.0, length_m, resolution):
                px, py, pyaw = self._pose_along(x, y, yaw, curvature, ds)
                self.x_array.append(px)
                self.y_array.append(py)
                self.yaw_array.append(pyaw)
                self.curvature_array.append(curvature)
                self.s_array.append(s + ds)
            x, y, yaw = self._pose_along(x, y, yaw, curvature, length_m)
            s += length_m
            self.joint_s_array.append(s)
        self.joint_s_array.pop()  # the end of the last segment is not a joint

        self.target_speed_mps = target_speed_kmph / 3.6
        self.speed_array = [self.target_speed_mps for _ in self.x_array]
        decel_len = min(100, len(self.speed_array))
        for i in range(decel_len):
            self.speed_array[-decel_len + i] = self.target_speed_mps * (decel_len - i - 1) / decel_len

        self.color = color

    @staticmethod
    def _pose_along(x: float, y: float, yaw: float, curvature: float,
                    distance_m: float) -> tuple[float, float, float]:
        """
        Pose after moving distance_m along a line or an arc from (x, y, yaw)
        Return: x[m], y[m], yaw[rad]
        """

        if curvature == 0.0:
            return x + distance_m * cos(yaw), y + distance_m * sin(yaw), yaw
        end_yaw = yaw + curvature * distance_m
        return (x + (sin(end_yaw) - sin(yaw)) / curvature,
                y - (cos(end_yaw) - cos(yaw)) / curvature,
                end_yaw)

    def distance_array(self) -> npt.NDArray[np.float64]:
        """
        Function to get distance[m] along course of each point
        Return: (number of points,)
        """

        return np.array(self.s_array)
