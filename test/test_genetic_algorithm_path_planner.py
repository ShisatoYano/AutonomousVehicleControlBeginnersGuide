"""
Unit tests for genetic_algorithm_path_planner.py

Author: Dimpi79
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/ga")
from genetic_algorithm_path_planner import (  # noqa: E402
    catmull_rom_spline,
    curvature_cost,
    path_length,
)


def test_catmull_rom_spline_passes_through_control_points():
    points = np.array([[0.0, 0.0], [1.0, 2.0], [3.0, 1.0]])

    spline = catmull_rom_spline(points, samples_per_segment=10)

    assert spline.shape == (21, 2)
    assert spline[[0, 10, 20]] == pytest.approx(points)


def test_catmull_rom_spline_interpolates_between_evenly_spaced_points():
    points = np.array([[1.0, 0.0], [2.0, 0.0], [3.0, 0.0], [4.0, 0.0]])

    spline = catmull_rom_spline(points, samples_per_segment=10)

    assert spline[10:20, 0] == pytest.approx(np.arange(2.0, 3.0, 0.1))


def test_path_length_uses_euclidean_distance():
    path = np.array([[0.0, 0.0], [3.0, 4.0]])

    assert path_length(path) == pytest.approx(5.0)


def test_curvature_cost_is_zero_for_a_straight_path():
    path = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]])

    assert curvature_cost(path) == pytest.approx(0.0, abs=1e-6)


def test_curvature_cost_squares_turning_angles():
    path = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])

    assert curvature_cost(path) == pytest.approx((np.pi / 2) ** 2)