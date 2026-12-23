"""
ransac_line_fitter.py

Author: Mohammed Shoaib Choudry
"""

import sys
from math import ceil, log
from pathlib import Path

import numpy as np
import numpy.typing as npt

sys.path.append(str(Path(__file__).absolute().parent) + "/../../array")
from xy_array import XYArray


def least_squares_line(points_xy: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """
    Fit a line to all the points by total least squares
    The line goes through the mean of the points, and its normal is the
    direction in which the points spread the least: the right singular
    vector of the centered points with the smallest singular value.
    points_xy: points as a 2xN array (row 0: x[m], row 1: y[m]), N >= 2
    Return: line (a, b, c) of a x + b y + c = 0 with a^2 + b^2 = 1
    """

    mean_xy = np.mean(points_xy, axis=1)
    _, _, vt = np.linalg.svd((points_xy.T - mean_xy), full_matrices=False)
    a, b = vt[-1]
    c = -(a * mean_xy[0] + b * mean_xy[1])
    return np.array([a, b, c])


def distances_to_line(points_xy: npt.NDArray[np.float64],
                      line: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """
    Distance of each point to the line
    points_xy: points as a 2xN array (row 0: x[m], row 1: y[m])
    line: (a, b, c) of a x + b y + c = 0 with a^2 + b^2 = 1
    Return: distances[m] as an array of N values
    """

    return np.abs(line[0] * points_xy[0] + line[1] * points_xy[1] + line[2])


def required_iterations(success_probability: float, inlier_ratio: float, sample_size: int = 2) -> int:
    """
    Number of iterations N = log(1 - p) / log(1 - w^s), so that with
    probability p at least one random sample has only inliers
    success_probability: probability p of drawing at least one sample of inliers only
    inlier_ratio: ratio w of inliers among the points
    sample_size: number of points s in one sample, 2 for a line
    Return: number of iterations, rounded up
    """

    return int(ceil(log(1.0 - success_probability) / log(1.0 - inlier_ratio ** sample_size)))


class RansacLineFitter:
    """
    Line fitting by RANSAC (random sample consensus)
    Repeats: pick 2 points at random, make the line through them, and count
    its inliers, the points closer to the line than a threshold. The line
    with the most inliers is refitted to its inliers by total least squares.
    Unlike a least-squares fit of all the points, the outliers (for example
    points of other obstacles in front of a wall) don't pull the line away.
    Reference: M. A. Fischler, R. C. Bolles, "Random sample consensus: a paradigm
    for model fitting with applications to image analysis and automated cartography",
    Communications of the ACM, 24(6), pp. 381-395, 1981.
    """

    def __init__(self, distance_threshold_m: float = 0.2, max_iterations: int = 100, seed: int | None = None):
        """
        Constructor
        distance_threshold_m: a point closer to the line than this is an inlier[m]
        max_iterations: number of random samples to try, see required_iterations()
        seed: seed of the random number generator, None for a random seed
        """

        self.distance_threshold_m = distance_threshold_m
        self.max_iterations = max_iterations
        self.rng = np.random.default_rng(seed)

    def fit(self, points_xy: npt.NDArray[np.float64]) -> tuple[npt.NDArray[np.float64] | None, npt.NDArray[np.bool_]]:
        """
        Fit a line to the points
        points_xy: points as a 2xN array (row 0: x[m], row 1: y[m])
        Return: line (a, b, c) of a x + b y + c = 0 with a^2 + b^2 = 1, or None
                when there are fewer than 2 points, and the inlier mask
                as a boolean array of N values
        """

        num_points = points_xy.shape[1]
        best_mask = np.zeros(num_points, dtype=bool)
        if num_points < 2:
            return None, best_mask

        for _ in range(self.max_iterations):
            i, j = self.rng.choice(num_points, size=2, replace=False)
            direction = points_xy[:, j] - points_xy[:, i]
            length = np.hypot(direction[0], direction[1])
            if length == 0.0:
                continue  # the two points are the same, so they make no line

            # unit normal of the line through the two points
            a, b = -direction[1] / length, direction[0] / length
            c = -(a * points_xy[0, i] + b * points_xy[1, i])
            mask = distances_to_line(points_xy, np.array([a, b, c])) < self.distance_threshold_m
            if np.count_nonzero(mask) > np.count_nonzero(best_mask):
                best_mask = mask

        if np.count_nonzero(best_mask) < 2:
            return None, best_mask

        # refit to the inliers, and take the inliers of the refitted line
        line = least_squares_line(points_xy[:, best_mask])
        return line, distances_to_line(points_xy, line) < self.distance_threshold_m


class RansacLineDetector:
    """
    Detector that finds one line in the LiDAR's point cloud with
    RansacLineFitter, and fits a least-squares line to the same points
    for comparison. Used as the detector of a vehicle.
    """

    def __init__(self, fitter: RansacLineFitter):
        """
        Constructor
        fitter: RansacLineFitter object
        """

        self.fitter = fitter
        self.points_xy = np.zeros((2, 0))
        self.ransac_line = None
        self.least_squares_line = None
        self.inlier_mask = np.zeros(0, dtype=bool)

    def update(self, point_cloud: list) -> None:
        """
        Function to fit both lines to the latest point cloud
        point_cloud: list of ScanPoint objects, on the sensor coordinate system
        """

        if len(point_cloud) < 2:
            self.points_xy = np.zeros((2, 0))
            self.ransac_line, self.least_squares_line = None, None
            self.inlier_mask = np.zeros(0, dtype=bool)
            return

        self.points_xy = np.hstack([point.get_point_array() for point in point_cloud])
        self.ransac_line, self.inlier_mask = self.fitter.fit(self.points_xy)
        self.least_squares_line = least_squares_line(self.points_xy)

    def _line_segment(self, line: npt.NDArray[np.float64],
                      points_xy: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        """
        Private function to make the segment of the line between the projections of the points
        line: (a, b, c) of a x + b y + c = 0 with a^2 + b^2 = 1
        points_xy: points as a 2xN array (row 0: x[m], row 1: y[m])
        Return: end points of the segment as a 2x2 array
        """

        direction = np.array([-line[1], line[0]])
        foot = -line[2] * line[:2]  # the point of the line closest to the origin
        positions = direction @ (points_xy - foot.reshape(2, 1))
        return foot.reshape(2, 1) + direction.reshape(2, 1) * np.array([[positions.min(), positions.max()]])

    def draw(self, axes, elems: list, x_m: float, y_m: float, yaw_rad: float) -> None:
        """
        Function to draw the inliers, the outliers and both lines
        axes: Axes object of figure
        elems: List of plot objects
        x_m: LiDAR's global position x[m]
        y_m: LiDAR's global position y[m]
        yaw_rad: Vehicle's yaw angle[rad]
        """

        if self.points_xy.shape[1] == 0:
            return

        if self.least_squares_line is not None:
            segment = XYArray(self._line_segment(self.least_squares_line, self.points_xy)).homogeneous_transformation(x_m, y_m, yaw_rad)
            elems += axes.plot(segment.get_x_data(), segment.get_y_data(), color='tab:orange', ls='--', lw=2,
                               label="Least squares (all points)")

        if self.ransac_line is not None:
            inliers = XYArray(self.points_xy[:, self.inlier_mask]).homogeneous_transformation(x_m, y_m, yaw_rad)
            outliers = XYArray(self.points_xy[:, ~self.inlier_mask]).homogeneous_transformation(x_m, y_m, yaw_rad)
            elems += axes.plot(inliers.get_x_data(), inliers.get_y_data(), marker='o', ls='', ms=4, color='tab:green',
                               label="RANSAC inliers")
            elems += axes.plot(outliers.get_x_data(), outliers.get_y_data(), marker='x', ls='', ms=5, color='tab:red',
                               label="Outliers")
            segment = XYArray(self._line_segment(self.ransac_line, self.points_xy[:, self.inlier_mask])).homogeneous_transformation(x_m, y_m, yaw_rad)
            elems += axes.plot(segment.get_x_data(), segment.get_y_data(), color='tab:green', lw=2, label="RANSAC")

        elems.append(axes.legend(loc='lower right', fontsize=9))
