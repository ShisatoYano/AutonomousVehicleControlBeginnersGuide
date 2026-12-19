"""
Unit test of GridMap

Author: Dipak Chaudhari
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")
from grid_map import GridMap


# 10[m] x 10[m] map with 1[m] grids, from (-5, -5) to (5, 5)
grid_map = GridMap(width_m=10.0, height_m=10.0, resolution_m=1.0, center_x_m=0.0, center_y_m=0.0)


def test_vector_index_inside_map():
    assert grid_map.calculate_vector_index_from_position(-5.0, -5.0) == 0
    assert grid_map.calculate_vector_index_from_position(0.5, 0.5) == 55
    assert grid_map.calculate_vector_index_from_position(4.9, 4.9) == 99


def test_vector_index_outside_map_is_none():
    assert grid_map.calculate_vector_index_from_position(100.0, 0.0) is None
    assert grid_map.calculate_vector_index_from_position(0.0, -6.0) is None
    assert grid_map.calculate_vector_index_from_position(-100.0, 100.0) is None


def test_vector_index_on_far_edge_is_none():
    # x = 5.0 is the right edge, one grid past the last column
    assert grid_map.calculate_vector_index_from_position(5.0, 0.0) is None
    assert grid_map.calculate_vector_index_from_position(0.0, 5.0) is None


def test_decimal_dimensions_keep_last_row_and_column():
    # 0.3 / 0.1 is slightly below 3 in floating point, but the map
    # still has three whole cells in each direction.
    decimal_map = GridMap(width_m=0.3, height_m=0.3, resolution_m=0.1)
    assert decimal_map.width_grids_num == 3
    assert decimal_map.height_grids_num == 3
    assert decimal_map.calculate_vector_index_from_position(0.1, 0.1) == 8


def test_partial_cell_is_still_left_out():
    partial_map = GridMap(width_m=0.29, height_m=0.29, resolution_m=0.1)
    assert partial_map.width_grids_num == 2
    assert partial_map.height_grids_num == 2

    # 0.35 m holds three whole 0.1 m cells and part of a fourth
    partial_map = GridMap(width_m=0.35, height_m=0.35, resolution_m=0.1)
    assert partial_map.width_grids_num == 3
    assert partial_map.height_grids_num == 3
