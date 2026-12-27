"""Test cell centers on a rectangular grid away from the origin."""

import sys
from pathlib import Path

import pytest

sys.path.append(str(Path(__file__).resolve().parents[1] / "src/components/mapping/grid"))
from grid_map import GridMap


def test_cell_centers_on_offset_rectangular_map():
    grid_map = GridMap(
        width_m=4.0, height_m=2.0, resolution_m=1.0, center_x_m=10.0, center_y_m=20.0
    )

    assert grid_map.calculate_xy_index_from_vector_index(6) == (2, 1)

    # The bottom-left corner is (8, 19), with four cells per row.
    center = grid_map.calculate_grid_center_xy_pos_from_vector_index
    assert center(6) == pytest.approx((10.5, 20.5))
    assert center(3) == pytest.approx((11.5, 19.5))

    for index in range(8):
        x, y = center(index)
        assert grid_map.calculate_vector_index_from_position(x, y) == index
