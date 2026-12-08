"""
Unit test of NdtMap

Author: Goldloli
GitHub: https://github.com/Goldloli
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/ndt")
from ndt_map import NdtMap
from ndt_grid import NdtGrid


def create_ndt_map(min_points_num: int = 3) -> NdtMap:
    # 10[m] x 10[m] map with 1[m] cells, from (-5, -5) to (5, 5)
    # vector index = y_idx * 10 + x_idx, x_idx = floor(x + 5), y_idx = floor(y + 5)
    return NdtMap(width_m=10.0, height_m=10.0, resolution_m=1.0,
                  center_x_m=0.0, center_y_m=0.0, min_points_num=min_points_num)


def grid_at(ndt_map: NdtMap, vector_index: int) -> NdtGrid:
    return ndt_map.map.get_grid_data(vector_index)


def test_new_map_has_no_populated_cell() -> None:
    ndt_map = create_ndt_map()

    for index in range(ndt_map.map.all_grids_num):
        assert grid_at(ndt_map, index).points_num == 0


def test_points_in_one_cell_are_summarized_by_mean_and_covariance() -> None:
    ndt_map = create_ndt_map()

    # all four points are in the cell from (0, 0) to (1, 1) -> 5 * 10 + 5 = 55
    points_x = [0.2, 0.7, 0.4, 0.9]
    points_y = [0.3, 0.8, 0.9, 0.1]
    ndt_map.update_map(points_x, points_y)

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 4
    # mean_x = (0.2 + 0.7 + 0.4 + 0.9) / 4, mean_y = (0.3 + 0.8 + 0.9 + 0.1) / 4
    assert grid.mean_x_m == pytest.approx(0.55)
    assert grid.mean_y_m == pytest.approx(0.525)
    np.testing.assert_allclose(grid.covariance,
                               np.cov(np.array(points_x), np.array(points_y)))


def test_covariance_matches_the_hand_computed_sample_covariance() -> None:
    ndt_map = create_ndt_map()

    # three collinear points in the cell from (0, 0) to (1, 1)
    # deviations from the mean (0.2, 0.4) are (-0.1, -0.2), (0, 0), (0.1, 0.2)
    # var_x = (0.01 + 0 + 0.01) / 2 = 0.01, var_y = (0.04 + 0 + 0.04) / 2 = 0.04
    # cov_xy = (0.02 + 0 + 0.02) / 2 = 0.02
    ndt_map.update_map([0.1, 0.2, 0.3], [0.2, 0.4, 0.6])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 3
    np.testing.assert_allclose(grid.covariance, [[0.01, 0.02], [0.02, 0.04]])


def test_cell_with_fewer_points_than_minimum_is_not_updated() -> None:
    ndt_map = create_ndt_map()

    # the default minimum is 3, so two points are not enough
    ndt_map.update_map([0.2, 0.7], [0.3, 0.8])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 0
    assert grid.mean_x_m is None
    assert grid.mean_y_m is None
    assert grid.covariance is None


def test_cell_is_not_updated_below_the_configured_minimum() -> None:
    ndt_map = create_ndt_map(min_points_num=5)

    # four points are in one cell but the minimum was raised to 5
    ndt_map.update_map([0.2, 0.4, 0.6, 0.8], [0.2, 0.4, 0.6, 0.8])

    assert grid_at(ndt_map, 55).points_num == 0


def test_later_update_with_fewer_points_does_not_replace_cell() -> None:
    ndt_map = create_ndt_map()

    # the cell stores 4 points first, then receives only 3
    ndt_map.update_map([0.2, 0.7, 0.4, 0.9], [0.3, 0.8, 0.9, 0.1])
    ndt_map.update_map([0.1, 0.2, 0.3], [0.1, 0.2, 0.3])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 4
    assert grid.mean_x_m == pytest.approx(0.55)
    assert grid.mean_y_m == pytest.approx(0.525)


def test_later_update_with_same_number_of_points_replaces_cell() -> None:
    ndt_map = create_ndt_map()

    ndt_map.update_map([0.1, 0.2, 0.3], [0.2, 0.4, 0.6])
    ndt_map.update_map([0.5, 0.6, 0.7], [0.3, 0.5, 0.7])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 3
    assert grid.mean_x_m == pytest.approx(0.6)
    assert grid.mean_y_m == pytest.approx(0.5)
    np.testing.assert_allclose(grid.covariance, [[0.01, 0.02], [0.02, 0.04]])


def test_later_update_with_more_points_replaces_cell() -> None:
    ndt_map = create_ndt_map()

    # the cell stores 3 points first, then receives 4
    ndt_map.update_map([0.1, 0.2, 0.3], [0.2, 0.4, 0.6])
    ndt_map.update_map([0.2, 0.7, 0.4, 0.9], [0.3, 0.8, 0.9, 0.1])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 4
    assert grid.mean_x_m == pytest.approx(0.55)
    assert grid.mean_y_m == pytest.approx(0.525)


def test_points_outside_map_are_ignored() -> None:
    ndt_map = create_ndt_map()

    # the right/top edges (5.0) belong to no cell, the others are beyond the map
    ndt_map.update_map([5.0, -5.1, 0.0, 0.0, 100.0],
                       [0.0, 0.0, 5.0, -5.01, -100.0])

    for index in range(ndt_map.map.all_grids_num):
        assert grid_at(ndt_map, index).points_num == 0


def test_only_points_inside_map_are_used_when_mixed_with_outside_points() -> None:
    ndt_map = create_ndt_map()

    # three points inside the cell from (0, 0) to (1, 1), two points outside
    ndt_map.update_map([0.2, 6.0, 0.4, -20.0, 0.8],
                       [0.3, 0.0, 0.6, 3.0, 0.9])

    grid = grid_at(ndt_map, 55)
    assert grid.points_num == 3
    assert grid.mean_x_m == pytest.approx((0.2 + 0.4 + 0.8) / 3)
    assert grid.mean_y_m == pytest.approx((0.3 + 0.6 + 0.9) / 3)


def test_each_cell_stores_its_own_normal_distribution() -> None:
    ndt_map = create_ndt_map()

    # three points in the cell from (0, 0) to (1, 1) -> 5 * 10 + 5 = 55
    # three points in the cell from (2, -2) to (3, -1) -> 3 * 10 + 7 = 37
    ndt_map.update_map([0.2, 0.4, 0.8, 2.5, 2.6, 2.9],
                       [0.3, 0.6, 0.9, -1.5, -1.2, -1.9])

    cell_55 = grid_at(ndt_map, 55)
    assert cell_55.points_num == 3
    assert cell_55.mean_x_m == pytest.approx((0.2 + 0.4 + 0.8) / 3)
    assert cell_55.mean_y_m == pytest.approx((0.3 + 0.6 + 0.9) / 3)

    cell_37 = grid_at(ndt_map, 37)
    assert cell_37.points_num == 3
    assert cell_37.mean_x_m == pytest.approx((2.5 + 2.6 + 2.9) / 3)
    assert cell_37.mean_y_m == pytest.approx((-1.5 - 1.2 - 1.9) / 3)

    # every other cell stays empty
    for index in range(ndt_map.map.all_grids_num):
        if index not in (55, 37):
            assert grid_at(ndt_map, index).points_num == 0
