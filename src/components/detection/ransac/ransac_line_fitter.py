"""
ransac_line_fitter.py

Author: jay23606
"""

import numpy as np
import numpy.typing as npt


def least_squares_line(points_xy: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """
    Total least squares line fit (principal axis of the points)
    points_xy: Points array, shape (2, N), [x_m, y_m] in each column
    return: Line coefficients [a, b, c] of a x + b y + c = 0 with a^2 + b^2 = 1
    """

    mean_xy = points_xy.mean(axis=1, keepdims=True)
    # left singular vectors of the centered points: the first one is the line
    # direction, the second one is the normal of the line
    u_mat, _, _ = np.linalg.svd(points_xy - mean_xy, full_matrices=False)
    a, b = u_mat[0, 1], u_mat[1, 1]
    c = -(a * mean_xy[0, 0] + b * mean_xy[1, 0])
    return np.array([a, b, c], dtype=np.float64)


class RansacLineFitter:
    """
    Line fitting class with RANSAC (random sample consensus)
    Points far from the line (outliers) are ignored when the line is estimated
    """

    def __init__(self, distance_threshold_m: float, max_iterations: int, seed: int):
        """
        Constructor
        distance_threshold_m: Maximum distance between a point and the line to be an inlier[m]
        max_iterations: Number of random samples (pairs of points) to try
        seed: Seed of the random number generator, for reproducible results
        """

        self.distance_threshold_m = distance_threshold_m
        self.max_iterations = max_iterations
        self.seed = seed

    def fit(self, points_xy: npt.NDArray[np.float64]) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.bool_]]:
        """
        Fit a line to 2D points with RANSAC, then refit it to the inliers by least squares
        points_xy: Points array, shape (2, N), [x_m, y_m] in each column (N >= 2)
        return: Tuple of line coefficients [a, b, c] (shape (3,)) and inlier mask (shape (N,))
        """

        rng = np.random.default_rng(self.seed)
        num_points = points_xy.shape[1]
        best_inlier_mask = np.zeros(num_points, dtype=np.bool_)
        best_count = 0

        for _ in range(self.max_iterations):
            # 1. pick 2 points at random and make the line through them
            i, j = rng.choice(num_points, size=2, replace=False)
            p_xy, q_xy = points_xy[:, i], points_xy[:, j]
            dir_xy = q_xy - p_xy
            length_m = np.hypot(dir_xy[0], dir_xy[1])
            if length_m < 1e-9: continue
            a, b = -dir_xy[1] / length_m, dir_xy[0] / length_m # unit normal of the line
            c = -(a * p_xy[0] + b * p_xy[1])

            # 2. count the inliers: points closer to the line than the threshold
            distance_m = np.abs(a * points_xy[0] + b * points_xy[1] + c)
            inlier_mask = distance_m < self.distance_threshold_m
            count = int(np.count_nonzero(inlier_mask))

            # 3. keep the line with the most inliers
            if count > best_count:
                best_count = count
                best_inlier_mask = inlier_mask

        # refit the line to the inliers with least squares
        line = least_squares_line(points_xy[:, best_inlier_mask])
        return line, best_inlier_mask
