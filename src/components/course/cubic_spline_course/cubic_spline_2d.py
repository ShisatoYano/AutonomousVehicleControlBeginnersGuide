"""
cubic_spline_2d.py

Author: Shisato Yano
"""

import numpy as np
import math

from cubic_spline import CubicSpline


class CubicSpline2D:
    """
    2D Cubic Spline class
    The equation numbers below are those of section 4.1 of the book:
    https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_tracking/cubic_spline.html

    It builds x(s) and y(s) over the cumulative chord length s.           (6)
    calc_yaw_angle() calculates the direction of the tangent.             (7)
    calc_curvature() calculates the signed curvature.                     (8)
    """

    def __init__(self, x_points, y_points):
        """
        Constructor
        x_points: List of x coordinates [m] of the points the course goes through, in driving order.
        y_points: List of y coordinates [m] of the same points.
        Two neighboring points must not be at the same place.

        The parameter s of the other methods is the cumulative chord length [m]:
        the distance from the first point measured along the straight lines between
        the given points (see _calc_base_points()), not along the curve.
        It starts at 0 at the first point and ends at self.s[-1] at the last one.
        """
        self.s = self._calc_base_points(x_points, y_points)
        self.sx = CubicSpline(self.s, x_points)
        self.sy = CubicSpline(self.s, y_points)
    
    def calc_interpolated_xy(self, s):
        """
        Function to calculate the position on the course
        s: Cumulative chord length [m] from the first point, 0 <= s <= self.s[-1]
        Return: Tuple (x, y) of the coordinates [m] at s, or (None, None) if s is out of that range
        """
        interpolated_x = self.sx.calculate_position(s)
        interpolated_y = self.sy.calculate_position(s)

        return interpolated_x, interpolated_y
    
    def calc_yaw_angle(self, s):
        """
        Function to calculate the yaw angle of the course, the direction of its tangent (7)
        s: Cumulative chord length [m] from the first point, 0 <= s <= self.s[-1]
        Return: Yaw angle [rad] at s, counterclockwise from the x axis, in the range [-pi, pi]
                given by math.atan2()
        """
        dx = self.sx.calculate_first_derivative(s)
        dy = self.sy.calculate_first_derivative(s)
        yaw_angle = math.atan2(dy, dx)
        return yaw_angle
    
    def calc_curvature(self, s):
        """
        Function to calculate the signed curvature of the course (8)
        s: Cumulative chord length [m] from the first point, 0 <= s <= self.s[-1]
        Return: Curvature [1/m] at s. Positive where the course turns left (counterclockwise),
                negative where it turns right (clockwise), 0 on a straight part.
                1 / |curvature| is the turning radius [m].
        """
        dx = self.sx.calculate_first_derivative(s)
        ddx = self.sx.calculate_second_derivative(s)

        dy = self.sy.calculate_first_derivative(s)
        ddy = self.sy.calculate_second_derivative(s)

        curvature = (ddy * dx - ddx * dy) / ((dx ** 2 + dy ** 2) ** (3/2))
        return curvature

    def _calc_base_points(self, x_points, y_points):
        dx = np.diff(x_points)
        dy = np.diff(y_points)
        self.ds = np.hypot(dx, dy)
        s = [0]
        s.extend(np.cumsum(self.ds))
        return s
