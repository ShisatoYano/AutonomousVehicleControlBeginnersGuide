"""
Test of Map construction by NDT algorithm

Author: Shisato Yano
"""

from pathlib import Path
import sys
import numpy as np
import pytest

from mapping_checks import assert_obstacles_mapped

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/mapping/ndt_map_construction")
import ndt_map_construction


def test_simulation():
    """
    The means lie on the obstacles' outlines, and each one lies inside its own cell,
    so a grid that is shifted against the points fails too.
    """

    ndt_map_construction.show_plot = False

    mapper, obst_list = ndt_map_construction.main()

    grid_map = mapper.map.map
    half_cell_m = grid_map.resolution_m / 2.0
    indices = [index for index in range(grid_map.all_grids_num) if grid_map.get_grid_data(index).points_num > 0]
    means_xy = np.array([(grid_map.get_grid_data(index).mean_x_m, grid_map.get_grid_data(index).mean_y_m)
                         for index in indices]).T
    centers_xy = np.array([grid_map.calculate_grid_center_xy_pos_from_vector_index(index) for index in indices]).T

    assert_obstacles_mapped(means_xy, obst_list, max_distance_m=half_cell_m)
    assert np.max(np.abs(means_xy - centers_xy)) < half_cell_m + 1e-6
