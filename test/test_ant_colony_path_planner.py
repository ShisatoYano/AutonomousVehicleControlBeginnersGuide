"""
test_ant_colony_path_planner.py

Author: xbsheng
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[1] / "src/components/plan/aco"))
from ant_colony_path_planner import AntColonyPathPlanner  # noqa: E402


def test_remove_cycles_cuts_out_loop_at_revisited_cell() -> None:
    path = [(0, 0), (1, 0), (2, 0), (1, 0), (1, 1)]

    assert AntColonyPathPlanner._remove_cycles(path) == [(0, 0), (1, 0), (1, 1)]


def test_prune_collinear_keeps_endpoints_and_corner() -> None:
    path = [(0, 0), (1, 0), (2, 0), (3, 1), (4, 2)]

    assert AntColonyPathPlanner._prune_collinear(path) == [(0, 0), (2, 0), (4, 2)]


def test_densify_path_rounds_intermediate_cells() -> None:
    path = [(0, 0), (10, 0)]

    dense = AntColonyPathPlanner._densify_path(path, max_step_cells=4)

    assert dense == [(0, 0), (3, 0), (7, 0), (10, 0)]
