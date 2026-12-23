"""
Test of PRM path planning and navigation simulation

Author: Erwin Lejeune
"""

from pathlib import Path
import sys
import numpy as np
import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/simulations/path_planning/prm_path_planning")
sys.path.append(abs_dir_path + "/../src/components/plan/prm")
sys.path.append(abs_dir_path + "/../src/components/visualization")
import prm_path_planning
from prm_path_planner import PrmPathPlanner
from min_max import MinMax


def test_simulation(tmp_path):
    prm_path_planning.show_plot = False
    prm_path_planning.output_dir = str(tmp_path)

    prm_path_planning.main()

    assert (tmp_path / "map.json").exists()
    assert (tmp_path / "path.json").exists()


@pytest.fixture
def planner(tmp_path: Path) -> PrmPathPlanner:
    """
    PRM planner on a 10 m x 10 m map with 0.5 m cells (a 20 x 20 grid) where
    only the cell from (5.0, 5.0) to (5.5, 5.5) is occupied.
    The planner builds its roadmap in the constructor, so the grid is saved to
    tmp_path first. No plot is drawn.
    """
    grid = np.zeros((20, 20))
    grid[10, 10] = 1
    map_file = tmp_path / "grid.npy"
    np.save(map_file, grid)
    return PrmPathPlanner((1.0, 1.0), (9.0, 9.0), str(map_file),
                          x_lim=MinMax(0, 10), y_lim=MinMax(0, 10),
                          gif_name=None, n_samples=10)


def test_line_cutting_the_corner_of_an_occupied_cell_is_blocked(planner):
    # 4.99 m long, but inside the occupied cell for only 9.5 cm near its
    # corner (5.0, 5.0): 21 points sampled along it all miss the cell
    assert not planner._line_collision_free((4.98, 5.18), (6.09, 0.31))
    assert not planner._line_collision_free((6.09, 0.31), (4.98, 5.18))


def test_line_grazing_a_corner_by_a_millimeter_is_blocked(planner):
    # Inside the occupied cell only in a 1.4 mm piece next to its corner
    # (5.5, 5.5)
    assert not planner._line_collision_free((1.0, 9.999), (8.999, 2.0))


def test_line_through_the_corner_point_of_an_occupied_cell_is_blocked(planner):
    # Touches the occupied cell only at its corner point (5.0, 5.0)
    assert not planner._line_collision_free((3.0, 7.0), (6.5, 3.5))
    assert not planner._line_collision_free((6.5, 3.5), (3.0, 7.0))


def test_line_passing_next_to_an_occupied_cell_is_free(planner):
    # Passes 1 mm outside the occupied cell's corner (5.5, 5.5)
    assert planner._line_collision_free((2.0, 9.001), (9.001, 2.0))
    # Runs along the column of cells left of the occupied cell
    assert planner._line_collision_free((4.75, 0.25), (4.75, 9.75))
