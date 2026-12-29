"""
Test of A* path planning and navigation simulation

Author: Shreyansh Shethia
"""

from collections import Counter
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_planning/astar_hybrid_path_planning")
import astar_hybrid_path_planning


def test_simulation(tmp_path):
    astar_hybrid_path_planning.show_plot = False
    astar_hybrid_path_planning.output_dir = str(tmp_path)
    astar_hybrid_path_planning.main()

    assert (tmp_path / "map.json").exists()
    assert (tmp_path / "path.json").exists()
    path = json.loads((tmp_path / "path.json").read_text())
    assert path
    assert all(-5 <= x < 55 and -20 <= y < 25 for x, y, _ in path)
    assert math.dist(path[-1][:2], (50, -10)) < 0.75


def plan_on_empty_map(tmp_path, start, goal):
    map_file = tmp_path / "map.npy"
    np.save(map_file, np.zeros((20, 20)))
    return astar_hybrid_path_planning.AStarHybridPathPlanner(
        start, goal, str(map_file),
        x_lim=astar_hybrid_path_planning.MinMax(0, 20),
        y_lim=astar_hybrid_path_planning.MinMax(0, 20),
        path_filename=str(tmp_path / "path.json"), visualize=False,
    )


def test_facing_outward_cannot_follow_the_edge_outside_the_map(tmp_path):
    # Even the two curved steps land just outside the left edge.
    planner = plan_on_empty_map(tmp_path, (2, 10, math.pi), (18, 10, 0))
    assert planner.explored_nodes == [(2, 10)]
    assert not planner.path
    assert not (tmp_path / "path.json").exists()


def test_search_has_at_most_one_expansion_per_heading_bin_and_cell(tmp_path):
    planner = plan_on_empty_map(tmp_path, (5, 3, 0), (15, 3, math.pi))
    visits = Counter(planner.explored_nodes)
    assert visits and max(visits.values()) <= 36
    if planner.path:
        path = json.loads((tmp_path / "path.json").read_text())
        assert all(0 <= x < 20 and 0 <= y < 20 for x, y, _ in path)


@pytest.mark.parametrize("start, goal", [
    ((-0.1, 5, 0), (1, 5, 0)),
    ((5, 19, 0), (5, 20, 0)),
])
def test_reject_outside_endpoints_even_within_goal_tolerance(tmp_path, start, goal):
    planner = plan_on_empty_map(tmp_path, start, goal)
    assert not planner.path
    assert not (tmp_path / "path.json").exists()
