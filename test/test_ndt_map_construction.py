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
    ndt_map_construction.show_plot = False

    mapper, obst_list = ndt_map_construction.main()

    means_xy = np.array([(grid.mean_x_m, grid.mean_y_m) for grid in mapper.map.map.data if grid.points_num > 0]).T
    assert_obstacles_mapped(means_xy, obst_list)
