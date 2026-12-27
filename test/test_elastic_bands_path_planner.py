"""
test_elastic_bands_path_planner.py

Author: Abdulrhman Yaghi
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/elastic_bands")
from elastic_bands_path_planner import _ElasticBandsOptimiser


def test_contraction_force_pulls_middle_bubble_toward_its_neighbors():
    # Distance field of 2 cells everywhere: every bubble radius is 2, so no bubble is inserted or removed
    optimiser = _ElasticBandsOptimiser([(0, 2), (2, 3), (4, 2)], np.full((10, 10), 2.0))
    assert [tuple(b.pos) for b in optimiser.bubbles] == [(0, 2), (2, 3), (4, 2)]

    # 0.3 * ((-2, -1) / sqrt(5) + (2, -1) / sqrt(5)) = (0, -0.6 / sqrt(5))
    assert optimiser._contraction_force(1) == pytest.approx([0.0, -0.6 / np.sqrt(5)])
    # The first and last bubbles stay at the start and the goal
    assert optimiser._contraction_force(0) == pytest.approx([0.0, 0.0])
    assert optimiser._contraction_force(2) == pytest.approx([0.0, 0.0])


def test_bubble_is_inserted_between_neighbors_that_are_too_far_apart():
    # Two bubbles of radius 1 are 2 cells apart, farther than 0.6 * (1 + 1) = 1.2,
    # so the constructor inserts a bubble at their midpoint
    optimiser = _ElasticBandsOptimiser([(2, 2), (4, 2)], np.full((10, 10), 1.0))
    assert [tuple(b.pos) for b in optimiser.bubbles] == [(2, 2), (3, 2), (4, 2)]
