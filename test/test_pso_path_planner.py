"""
test_pso_path_planner.py

Unit tests for PsoPathPlanner coordinate conversion and boundary handling.

Author: Hiue259
"""

import sys
from pathlib import Path

import numpy as np

sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/plan/pso"
)
sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/visualization"
)
from min_max import MinMax
from pso_path_planner import PsoPathPlanner


def _make_planner(tmp_path, x_lim=None, y_lim=None):
    grid = np.zeros((10, 10))
    grid[5, 5] = 1
    map_file = tmp_path / "map.npy"
    np.save(map_file, grid)
    return PsoPathPlanner(
        start=(1.5, 1.5),
        goal=(8.5, 8.5),
        map_file=str(map_file),
        x_lim=x_lim or MinMax(0, 10),
        y_lim=y_lim or MinMax(0, 10),
        gif_name=None,
        n_particles=1,
        max_iter=1,
    )


def test_world_to_grid_floors_coordinates_outside_left_and_bottom_edges(tmp_path):
    planner = _make_planner(tmp_path)

    assert planner._world_to_grid((-0.5, 1.5)) == (-1, 1)
    assert planner._world_to_grid((1.5, -0.5)) == (1, -1)
    assert planner._world_to_grid((0.0, 0.0)) == (0, 0)
    assert planner._world_to_grid((10.5, 1.5)) == (10, 1)


def test_out_of_bounds_points_are_not_free_and_receive_obstacle_penalty(tmp_path):
    planner = _make_planner(tmp_path)

    for pt in [(-0.5, 1.5), (1.5, -0.5), (10.5, 1.5), (1.5, 10.5)]:
        assert not planner._is_free(pt)
        assert planner._obstacle_proximity_penalty(np.array(pt)) == planner._OBSTACLE_PENALTY

    assert planner._is_free((0.5, 0.5))


def test_world_to_grid_handles_negative_origin_offset(tmp_path):
    planner = _make_planner(tmp_path, x_lim=MinMax(-5, 5), y_lim=MinMax(-5, 5))

    assert planner._world_to_grid((-5.5, 0.5)) == (-1, 5)
    assert planner._world_to_grid((0.5, -5.5)) == (5, -1)
    assert not planner._is_free((-5.5, 0.5))
    assert not planner._is_free((0.5, -5.5))
    assert planner._is_free((-4.5, -4.5))
