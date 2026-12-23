"""
Unit test of RansacLineFitter and least_squares_line

Author: Mohammed Shoaib Choudry
"""

import sys
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/detection/ransac")
from ransac_line_fitter import RansacLineFitter, least_squares_line, distances_to_line, required_iterations

# The true line y = 0.5 x + 2, as a x + b y + c = 0 with a^2 + b^2 = 1
TRUE_LINE = np.array([0.5, -1.0, 2.0]) / np.hypot(0.5, 1.0)
NUM_POINTS = 100
OUTLIER_RATIO = 0.3


def angle_error_deg(line1: npt.NDArray[np.float64], line2: npt.NDArray[np.float64]) -> float:
    """Return the angle between the two lines[deg], from 0 to 90."""
    cos_angle = abs(line1[0] * line2[0] + line1[1] * line2[1])
    return float(np.degrees(np.arccos(min(cos_angle, 1.0))))


def same_sign(line: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
    """Return the line with the sign of TRUE_LINE, since (a, b, c) and (-a, -b, -c) are the same line."""
    return line if line @ TRUE_LINE > 0 else -line


def points_with_outliers() -> tuple[npt.NDArray[np.float64], npt.NDArray[np.bool_]]:
    """Return 2xN points: 70 % on TRUE_LINE with 2 cm noise, 30 % spread at random, and the mask of the points on the line."""
    rng = np.random.default_rng(1)
    num_outliers = int(NUM_POINTS * OUTLIER_RATIO)
    num_inliers = NUM_POINTS - num_outliers

    x = rng.uniform(0.0, 20.0, num_inliers)
    on_line = np.vstack((x, 0.5 * x + 2.0 + rng.normal(0.0, 0.02, num_inliers)))
    # outliers are at least 1 m away from the line
    outliers = np.vstack((rng.uniform(0.0, 20.0, num_outliers), rng.uniform(-10.0, 25.0, num_outliers)))
    outliers = outliers[:, distances_to_line(outliers, TRUE_LINE) > 1.0]

    points = np.hstack((on_line, outliers))
    mask = np.concatenate((np.ones(num_inliers, dtype=bool), np.zeros(outliers.shape[1], dtype=bool)))
    return points, mask


def test_least_squares_line_of_points_on_a_line_is_that_line() -> None:
    x = np.linspace(-5.0, 5.0, 11)
    points = np.vstack((x, 0.5 * x + 2.0))

    line = same_sign(least_squares_line(points))

    np.testing.assert_allclose(line, TRUE_LINE, atol=1e-12)
    assert line[0]**2 + line[1]**2 == pytest.approx(1.0)


def test_least_squares_line_of_a_vertical_line() -> None:
    # total least squares also fits x = 3, which y = m x + q can't express
    points = np.vstack((np.full(5, 3.0), np.linspace(0.0, 4.0, 5)))

    line = least_squares_line(points)

    np.testing.assert_allclose(distances_to_line(points, line), 0.0, atol=1e-12)


def test_ransac_recovers_the_line_from_points_with_30_percent_outliers() -> None:
    points, on_line = points_with_outliers()
    fitter = RansacLineFitter(distance_threshold_m=0.1, max_iterations=required_iterations(0.99, 0.7), seed=0)

    line, inliers = fitter.fit(points)

    assert line is not None
    assert line[0]**2 + line[1]**2 == pytest.approx(1.0)
    assert angle_error_deg(line, TRUE_LINE) < 0.5
    np.testing.assert_allclose(same_sign(line)[2], TRUE_LINE[2], atol=0.05)
    np.testing.assert_array_equal(inliers, on_line)


def test_least_squares_line_is_pulled_away_by_the_same_outliers() -> None:
    # Makes sure the RANSAC test above isn't trivial
    points, _ = points_with_outliers()

    assert angle_error_deg(least_squares_line(points), TRUE_LINE) > 5.0


def test_ransac_with_the_same_seed_gives_the_same_result() -> None:
    # with one iteration, the result depends on the one random sample
    points, _ = points_with_outliers()
    results = [RansacLineFitter(max_iterations=1, seed=seed).fit(points) for seed in [3, 3, 4]]

    np.testing.assert_array_equal(results[0][0], results[1][0])
    np.testing.assert_array_equal(results[0][1], results[1][1])
    assert not np.array_equal(results[0][1], results[2][1])  # another seed draws another sample


@pytest.mark.parametrize("num_points", [0, 1])
def test_ransac_returns_no_line_for_fewer_than_two_points(num_points: int) -> None:
    line, inliers = RansacLineFitter(seed=0).fit(np.zeros((2, num_points)))

    assert line is None
    assert inliers.shape == (num_points,)
    assert not inliers.any()


def test_required_iterations() -> None:
    # N = log(1 - p) / log(1 - w^2), rounded up
    assert required_iterations(0.99, 0.5) == 17
    assert required_iterations(0.99, 0.7) == 7
    assert required_iterations(0.99, 0.9) == 3
