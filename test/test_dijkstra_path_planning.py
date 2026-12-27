"""
Test of Dijkstra path planning and navigation simulation

Author: Ashish Varma
"""

from pathlib import Path
import sys
import pytest

from path_planning_checks import assert_course_planned

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_planning/dijkstra_path_planning")
import dijkstra_path_planning


def test_simulation(tmp_path):
    dijkstra_path_planning.show_plot = False
    dijkstra_path_planning.output_dir = str(tmp_path)

    course, obst_list = dijkstra_path_planning.main()

    assert (tmp_path / "map.json").exists()
    assert (tmp_path / "path.json").exists()
    assert_course_planned(course, obst_list, start_m=(0, 0), goal_m=(50, -10))
