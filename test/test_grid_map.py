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


def test_vector_index_of_top_right_cell_on_fractional_map():
    small_map = GridMap(width_m=0.3, height_m=0.3, resolution_m=0.1)
    assert small_map.width_grids_num == 3
    assert small_map.height_grids_num == 3
    assert small_map.calculate_vector_index_from_position(0.1, 0.1) == 8


def test_point_on_cell_border_goes_to_the_cell_it_starts():
    # 0.3 / 0.1 is 2.9999999999999996 in floating point, so the border at x = 0.3 must still start column 3
    unit_map = GridMap(width_m=1.0, height_m=1.0, resolution_m=0.1, center_x_m=0.5, center_y_m=0.5)
    assert unit_map.calculate_vector_index_from_position(0.3, 0.0) == 3
    assert unit_map.calculate_vector_index_from_position(0.0, 0.3) == 30


def test_point_on_far_border_of_fractional_map_is_none():
    small_map = GridMap(width_m=0.3, height_m=0.3, resolution_m=0.1)
    assert small_map.calculate_vector_index_from_position(0.15, 0.0) is None
    assert small_map.calculate_vector_index_from_position(0.0, 0.15) is None
    assert small_map.calculate_vector_index_from_position(-0.15, -0.15) == 0


def test_grids_that_do_not_fit_are_not_counted():
    small_map = GridMap(width_m=0.29, height_m=0.29, resolution_m=0.1)
    assert small_map.width_grids_num == 2
    assert small_map.height_grids_num == 2
