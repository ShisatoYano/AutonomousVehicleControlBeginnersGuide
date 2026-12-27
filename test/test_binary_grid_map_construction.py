"""
Test of Binary grid map construction

Author: Shisato Yano
Updated by: Bhavesh Lokesh Agarwal
"""

from pathlib import Path
import sys
import pytest

from mapping_checks import assert_obstacles_mapped, marked_cells_xy

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/mapping/binary_grid_map_construction")
import binary_grid_map_construction


def test_simulation():
    binary_grid_map_construction.show_plot = False

    mapper, obst_list = binary_grid_map_construction.main()

    assert_obstacles_mapped(marked_cells_xy(mapper.map.map, min_value=1.0), obst_list)

