"""
Test of Cost grid map construction

Author: Bhavesh Lokesh Agarwal
"""

from pathlib import Path
import sys
import numpy as np
import pytest

from mapping_checks import assert_obstacles_mapped, distance_to_outline_m, marked_cells_xy

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/mapping/cost_grid_map_construction")
import cost_grid_map_construction


def test_simulation():
    cost_grid_map_construction.show_plot = False

    mapper, obst_list = cost_grid_map_construction.main()

    assert_obstacles_mapped(marked_cells_xy(mapper.map.map, min_value=1.0), obst_list)
    full_cost_xy = marked_cells_xy(mapper.map.map, min_value=mapper.map.max_cost)
    assert full_cost_xy.shape[1] > 0
    distances_m = [distance_to_outline_m(full_cost_xy, obstacle) for obstacle in obst_list.get_list()]
    assert np.max(np.min(distances_m, axis=0)) < mapper.map.map.resolution_m

