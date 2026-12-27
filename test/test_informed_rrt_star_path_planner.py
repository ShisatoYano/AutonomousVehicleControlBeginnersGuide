"""
Unit tests of InformedRrtStarPathPlanner: where sample_informed() draws points
(inside the informed ellipse once a path is found, over the whole map before),
and that the cost of the best path is the length of that path.
"""

import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/informed_rrt_star")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/visualization")
from informed_rrt_star_path_planner import InformedRrtStarPathPlanner
from min_max import MinMax


START = (2.0, 3.0)
GOAL = (8.0, 7.0)


@pytest.fixture
def planner(tmp_path):
    map_file = tmp_path / "map.json"
    with open(map_file, "w") as f:
        json.dump(np.zeros((10, 10)).tolist(), f)
    return InformedRrtStarPathPlanner(
        START, GOAL, str(map_file),
        x_lim=MinMax(0, 10), y_lim=MinMax(0, 10),
        path_filename=str(tmp_path / "path.json"),
        gif_name=None, max_iterations=1,
    )


def _focal_sum(point):
    p = np.array(point)
    return np.linalg.norm(p - np.array(START)) + np.linalg.norm(p - np.array(GOAL))


def test_points_fall_inside_the_ellipse_once_a_path_is_found(planner):
    np.random.seed(0)
    sums = [_focal_sum(planner.sample_informed(9.0)) for _ in range(1000)]

    assert max(sums) <= 9.0 + 1e-9
    # The points reach the edge of the ellipse (8.9997 with seed 0).
    assert max(sums) > 0.99 * 9.0


def test_points_cover_the_whole_map_before_a_path_is_found(planner):
    np.random.seed(0)
    points = np.array([planner.sample_informed(float("inf")) for _ in range(1000)])

    assert np.all((points >= 0.0) & (points <= 10.0))
    # About (5.03, 5.04) with seed 0.
    assert points[:, 0].mean() == pytest.approx(5.0, abs=0.5)
    assert points[:, 1].mean() == pytest.approx(5.0, abs=0.5)


def test_best_cost_is_the_length_of_the_best_path(tmp_path):
    # A wall with a gap at the top, so the path is improved many times.
    grid = np.zeros((20, 20))
    grid[:12, 10] = 1
    map_file = tmp_path / "map.json"
    with open(map_file, "w") as f:
        json.dump(grid.tolist(), f)

    np.random.seed(0)
    planner = InformedRrtStarPathPlanner(
        (3.0, 3.0), (17.0, 3.0), str(map_file),
        x_lim=MinMax(0, 20), y_lim=MinMax(0, 20),
        path_filename=str(tmp_path / "path.json"),
        gif_name=None, max_iterations=500, step_size=2.0,
    )

    found = [(cost, path) for cost, path in zip(planner.cost_history, planner.path_history) if path]
    assert len(found) > 0
    for cost, path in found:
        assert cost == pytest.approx(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
