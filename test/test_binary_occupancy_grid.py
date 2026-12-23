"""
Unit test of BinaryOccupancyGrid

Author: abedinm, starflowerH
"""

import json
import sys
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pytest

SRC_DIR = str(Path(__file__).absolute().parent) + "/../src/components"
sys.path.append(SRC_DIR + "/mapping/grid")
sys.path.append(SRC_DIR + "/visualization")
sys.path.append(SRC_DIR + "/obstacle")
sys.path.append(SRC_DIR + "/state")
from binary_occupancy_grid import BinaryOccupancyGrid
from min_max import MinMax
from obstacle import Obstacle
from obstacle_list import ObstacleList
from state import State

FREE = 0.0
CLEARANCE = 0.75
OBSTACLE = 1.0


def _grid(clearance: float = 1.0, map_path: str = "map.npy") -> BinaryOccupancyGrid:
    """
    20[m] x 20[m] map with 1[m] cells from (0, 0) to (20, 20)
    map[y_idx, x_idx] is the cell whose lower-left corner is (x_idx, y_idx)
    """
    return BinaryOccupancyGrid(MinMax(0, 20), MinMax(0, 20), 1.0, clearance, map_path)


def _obstacles(x_m: float, y_m: float, yaw_rad: float = 0.0,
               length_m: float = 2.0, width_m: float = 1.0) -> ObstacleList:
    """
    Obstacle list with one obstacle, length_m and width_m are half sizes
    """
    obst_list = ObstacleList()
    obst_list.add_obstacle(Obstacle(State(x_m=x_m, y_m=y_m, yaw_rad=yaw_rad),
                                    length_m=length_m, width_m=width_m))
    return obst_list


def _marked(grid: BinaryOccupancyGrid) -> npt.NDArray[np.float64]:
    """
    Map (20, 20) after adding one obstacle at (10, 5) with half size 2 x 1 and the grid's clearance (1 m in most tests)
    The obstacle covers x 8..12, y 4..6, and a clearance of 1 covers x 7..13, y 3..7
    """
    grid.add_object(_obstacles(10.0, 5.0))
    return grid.map


def test_new_grid_is_all_free():
    grid = _grid()
    assert grid.map.shape == (20, 20)
    assert np.all(grid.map == FREE)


def test_grid_shape_follows_limits_and_resolution():
    grid = BinaryOccupancyGrid(MinMax(-5, 55), MinMax(-20, 25), 0.5, 1.0, "map.npy")
    # shape is (rows, columns) = (y cells, x cells)
    assert grid.map.shape == (90, 120)
    assert grid.x_range[0] == -5 and grid.y_range[0] == -20


def test_obstacle_cells_are_marked_as_obstacle():
    map = _marked(_grid())
    assert np.all(map[4:6, 8:12] == OBSTACLE)
    assert np.count_nonzero(map == OBSTACLE) == 8


def test_clearance_surrounds_the_obstacle():
    map = _marked(_grid(clearance=1.0))
    # 6 x 4 cells in total, minus the 4 x 2 obstacle cells
    assert np.count_nonzero(map == CLEARANCE) == 24 - 8
    assert np.all(map[3:7, 7:13] >= CLEARANCE)
    assert map[3, 7] == CLEARANCE


def test_cells_outside_the_clearance_stay_free():
    map = _marked(_grid(clearance=1.0))
    assert np.count_nonzero(map == FREE) == 400 - 24
    assert map[2, 10] == FREE
    assert map[5, 13] == FREE


def test_zero_clearance_marks_only_the_obstacle():
    map = _marked(_grid(clearance=0.0))
    assert np.count_nonzero(map == CLEARANCE) == 0
    assert np.count_nonzero(map == OBSTACLE) == 8


def test_obstacle_value_is_not_lowered_by_overlapping_clearance():
    grid = _grid(clearance=1.0)
    obst_list = _obstacles(10.0, 5.0)
    # the second obstacle's clearance covers row 5, which is the first obstacle's top row
    obst_list.add_obstacle(Obstacle(State(x_m=10.0, y_m=7.0), length_m=2.0, width_m=1.0))
    grid.add_object(obst_list)
    assert np.all(grid.map[4:6, 8:12] == OBSTACLE)
    assert np.all(grid.map[6:8, 8:12] == OBSTACLE)


def test_rotation_by_90_deg_swaps_length_and_width():
    rotated = _grid(clearance=0.0)
    rotated.add_object(_obstacles(10.0, 10.0, yaw_rad=np.pi / 2, length_m=3.0, width_m=1.0))
    swapped = _grid(clearance=0.0)
    swapped.add_object(_obstacles(10.0, 10.0, length_m=1.0, width_m=3.0))
    assert np.array_equal(rotated.map, swapped.map)
    assert np.count_nonzero(rotated.map == OBSTACLE) == 2 * 6


def test_obstacle_partly_outside_the_map_is_cut_at_the_edge():
    grid = _grid(clearance=0.0)
    grid.add_object(_obstacles(0.0, 10.0))
    # x from -2 to 2 and y from 9 to 11: only x 0..2 is inside the map
    assert np.count_nonzero(grid.map == OBSTACLE) == 2 * 2
    assert np.all(grid.map[9:11, 0:2] == OBSTACLE)


def test_point_in_polygon():
    grid = _grid()
    square = np.array([[0.0, 0.0], [0.0, 2.0], [2.0, 2.0], [2.0, 0.0]])
    assert grid._point_in_polygon(1.0, 1.0, square)
    assert not grid._point_in_polygon(3.0, 1.0, square)
    assert not grid._point_in_polygon(1.0, -1.0, square)


def test_save_map_as_npy(tmp_path):
    path = str(tmp_path / "map.npy")
    grid = _grid(map_path=path)
    grid.add_object(_obstacles(10.0, 5.0))
    grid.save_map()
    assert np.array_equal(np.load(path), grid.map)


def test_save_map_as_json(tmp_path):
    path = str(tmp_path / "map.json")
    grid = _grid(map_path=path)
    grid.add_object(_obstacles(10.0, 5.0))
    grid.save_map()
    with open(path) as f:
        assert np.array_equal(np.array(json.load(f)), grid.map)


def test_save_map_as_png(tmp_path):
    path = tmp_path / "map.png"
    grid = _grid(map_path=str(path))
    grid.save_map()
    assert path.stat().st_size > 0


def test_save_map_with_unsupported_extension_raises(tmp_path):
    grid = _grid(map_path=str(tmp_path / "map.txt"))
    with pytest.raises(ValueError):
        grid.save_map()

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


def test_obstacle_is_marked_on_a_grid_with_offset_origin_and_half_meter_cells():
    # x from -5 to 15 and y from -10 to 10 with 0.5 m cells: 40 x 40 cells
    grid = BinaryOccupancyGrid(MinMax(-5, 15), MinMax(-10, 10), 0.5, 0.0, "map.npy")
    grid.add_object(_obstacles(2.0, -3.0, length_m=1.0, width_m=0.5))
    # x 1..3 is columns 12..15, y -3.5..-2.5 is rows 13..14
    assert np.all(grid.map[13:15, 12:16] == OBSTACLE)
    assert np.count_nonzero(grid.map == OBSTACLE) == 8
