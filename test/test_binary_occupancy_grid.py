"""
Unit test of BinaryOccupancyGrid

Author: starflowerH
"""

import sys
from pathlib import Path

import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")
from binary_occupancy_grid import BinaryOccupancyGrid
from min_max import MinMax
from obstacle import Obstacle
from obstacle_list import ObstacleList
from state import State


def make_grid(
    x_min: float = 0.0,
    x_max: float = 20.0,
    y_min: float = 0.0,
    y_max: float = 20.0,
    resolution: float = 1.0,
    clearance: float = 0.0,
) -> BinaryOccupancyGrid:
    return BinaryOccupancyGrid(
        MinMax(x_min, x_max),
        MinMax(y_min, y_max),
        resolution=resolution,
        clearance=clearance,
        map_path="test_map.npy",
    )


def test_obstacle_not_aligned_to_cell_borders_marks_top_row_and_right_column():
    # Obstacle centered at (10.3, 10.3) with half-size 2.3 m spans [8.0, 12.6] in x and y.
    # Cells 8..12 have centers 8.5..12.5 inside [8.0, 12.6], so all 5 x 5 = 25 cells must be marked.
    grid = make_grid()
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=10.3, y_m=10.3), length_m=2.3, width_m=2.3))

    grid.add_object(obstacles)

    assert np.sum(grid.map == 1.0) == 25
    assert np.all(grid.map[8:13, 8:13] == 1.0)
    outside = grid.map.copy()
    outside[8:13, 8:13] = 0.0
    assert np.all(outside == 0.0)


def test_clearance_area_not_aligned_to_cell_borders_marks_full_extent():
    # Obstacle spans [9.0, 11.6] -> cells 9..11 (centers 9.5..11.5) -> 3 x 3 = 9 cells at 1.0.
    # Clearance of 1.0 m expands bounds to [8.0, 12.6] -> cells 8..12 -> 5 x 5 = 25 cells total
    # (9 obstacle cells at 1.0 + 16 clearance cells at 0.75).
    grid = make_grid(clearance=1.0)
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=10.3, y_m=10.3), length_m=1.3, width_m=1.3))

    grid.add_object(obstacles)

    assert np.sum(grid.map == 1.0) == 9
    assert np.sum(grid.map == 0.75) == 16
    assert np.all(grid.map[9:12, 9:12] == 1.0)
    assert np.all(grid.map[8:13, 8:13] >= 0.75)


def test_obstacle_aligned_to_cell_borders_keeps_exact_extent():
    # Obstacle spans [8.0, 12.0] -> cells 8..11 (centers 8.5..11.5) -> 4 x 4 = 16 cells.
    grid = make_grid()
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=10.0, y_m=10.0), length_m=2.0, width_m=2.0))

    grid.add_object(obstacles)

    assert np.sum(grid.map == 1.0) == 16
    assert np.all(grid.map[8:12, 8:12] == 1.0)


def test_obstacle_extending_past_map_upper_bounds_is_clamped():
    # Obstacle spans [17.4, 21.6] -> valid cells inside [0, 20) are 17, 18, 19 (centers 17.5..19.5).
    grid = make_grid()
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=19.5, y_m=19.5), length_m=2.1, width_m=2.1))

    grid.add_object(obstacles)

    assert np.sum(grid.map == 1.0) == 9
    assert np.all(grid.map[17:20, 17:20] == 1.0)
