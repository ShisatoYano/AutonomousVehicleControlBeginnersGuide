"""
Unit test of AStarBidirectionalPathPlanner

Author: Apoorva Singhal
"""

import heapq
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/astar_bidirectional")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/visualization")
from astar_bidirectional_path_planner import AStarBidirectionalPathPlanner
from min_max import MinMax


def create_planner(tmp_path, grid, start, goal, weight):
    # 1[m] cells from (0, 0), so a world position is also a grid index
    map_file = tmp_path / "map.json"
    map_file.write_text(json.dumps(grid.tolist()))
    height, width = grid.shape
    return AStarBidirectionalPathPlanner(start, goal, str(map_file), weight=weight,
                                         x_lim=MinMax(0, width), y_lim=MinMax(0, height))


def path_cost(planner, path):
    return sum(planner.get_cost(a, b) for a, b in zip(path[:-1], path[1:]))


def dijkstra_cost(planner, start, goal):
    # exact shortest cost on the same 8-connected grid as the planner
    cost_so_far = {start: 0.0}
    open_list = [(0.0, start)]
    while open_list:
        cost, current = heapq.heappop(open_list)
        if current == goal:
            return cost
        if cost > cost_so_far[current]:
            continue
        for neighbor in planner.get_neighbors(current):
            new_cost = cost + planner.get_cost(current, neighbor)
            if new_cost < cost_so_far.get(neighbor, np.inf):
                cost_so_far[neighbor] = new_cost
                heapq.heappush(open_list, (new_cost, neighbor))
    return np.inf


def random_grid(seed, size=20, obstacle_rate=0.25):
    grid = (np.random.default_rng(seed).random((size, size)) < obstacle_rate).astype(int)
    grid[0, 0] = 0
    grid[size - 1, size - 1] = 0
    return grid


@pytest.mark.parametrize("seed", range(30))
def test_path_cost_equals_dijkstra_without_heuristic(tmp_path, seed):
    grid = random_grid(seed)
    planner = create_planner(tmp_path, grid, (0, 0), (19, 19), weight=0.0)

    expected = dijkstra_cost(planner, (0, 0), (19, 19))

    if np.isinf(expected):
        assert planner.path == []
    else:
        assert planner.path[0] == (0, 0)
        assert planner.path[-1] == (19, 19)
        assert path_cost(planner, planner.path) == pytest.approx(expected)


def test_shortest_path_on_empty_grid_without_heuristic(tmp_path):
    grid = np.zeros((20, 20), dtype=int)
    planner = create_planner(tmp_path, grid, (0, 0), (15, 5), weight=0.0)

    # 5 diagonal moves and 10 straight moves
    assert path_cost(planner, planner.path) == pytest.approx(10.0 + 5.0 * np.sqrt(2.0))


def test_path_follows_free_neighbor_cells(tmp_path):
    grid = random_grid(seed=3)
    planner = create_planner(tmp_path, grid, (0, 0), (19, 19), weight=1.0)

    assert planner.path[0] == (0, 0)
    assert planner.path[-1] == (19, 19)
    for a, b in zip(planner.path[:-1], planner.path[1:]):
        assert b in planner.get_neighbors(a)


def test_start_equal_to_goal_gives_one_cell_path(tmp_path):
    grid = np.zeros((5, 5), dtype=int)
    planner = create_planner(tmp_path, grid, (2, 2), (2, 2), weight=0.0)

    assert planner.path == [(2, 2)]
