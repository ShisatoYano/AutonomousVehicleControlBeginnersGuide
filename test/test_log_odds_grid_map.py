"""
Unit test of the log-odds occupancy grid map

Author: Akshaj V Nair
"""

from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/log_odds")
from log_odds_grid_map import LogOddsGridMap, bresenham_line


def small_map():
    # 10 x 10 cells of 1 m, the bottom-left corner at (0, 0)
    return LogOddsGridMap(width_m=10.0, height_m=10.0, resolution_m=1.0, center_x_m=5.0, center_y_m=5.0)


def test_bresenham_line_includes_both_ends_and_has_no_gap():
    assert bresenham_line(0, 0, 4, 0) == [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]
    assert bresenham_line(0, 0, 3, 3) == [(0, 0), (1, 1), (2, 2), (3, 3)]
    cells = bresenham_line(1, 2, 7, 5)
    assert cells[0] == (1, 2) and cells[-1] == (7, 5)
    for (x0, y0), (x1, y1) in zip(cells, cells[1:]):
        assert max(abs(x1 - x0), abs(y1 - y0)) == 1


def test_unknown_cell_has_probability_one_half():
    assert small_map().get_probability_at(3.5, 3.5) == 0.5


def test_one_ray_makes_its_end_cell_occupied_and_the_cells_before_it_free():
    grid = small_map()
    grid.update_ray(0.5, 0.5, 5.5, 0.5)
    assert grid.get_probability_at(5.5, 0.5) > 0.5
    for x_m in (0.5, 1.5, 2.5, 3.5, 4.5):
        assert grid.get_probability_at(x_m, 0.5) < 0.5
    # cells beyond the end of the ray stay unknown
    assert grid.get_probability_at(6.5, 0.5) == 0.5


def test_log_odds_is_clamped_so_a_cell_can_change_again():
    grid = small_map()
    for _ in range(100):
        grid.update_ray(0.5, 0.5, 5.5, 0.5)
    assert grid.map.get_grid_data(grid.map.calculate_vector_index_from_position(5.5, 0.5)).get_data() == grid.l_max
    # the obstacle left: rays now pass through the cell and end farther away
    for _ in range(100):
        grid.update_ray(0.5, 0.5, 8.5, 0.5)
    assert grid.get_probability_at(5.5, 0.5) < 0.5
    assert grid.map.get_grid_data(grid.map.calculate_vector_index_from_position(5.5, 0.5)).get_data() == grid.l_min


def test_ray_outside_the_map_is_ignored_where_it_leaves_the_map():
    grid = small_map()
    grid.update_ray(-3.5, 0.5, 2.5, 0.5)
    assert grid.get_probability_at(2.5, 0.5) > 0.5
    assert grid.get_probability_at(0.5, 0.5) < 0.5
