"""
test_prm_path_planner.py

Unit test of the PRM planner's Dijkstra search

Author: SaltGardenia
"""

import math
import sys
from pathlib import Path

import numpy as np

SRC_DIR = str(Path(__file__).absolute().parent) + "/../src"
sys.path.append(SRC_DIR + "/components/plan/prm")
sys.path.append(SRC_DIR + "/components/visualization")
from prm_path_planner import PrmPathPlanner  # noqa: E402
from min_max import MinMax  # noqa: E402

Point = tuple[float, float]

# Start and goal passed to the constructor; S and G replace them in the road map
START: Point = (0.5, 0.5)
GOAL: Point = (4.5, 0.5)
S: Point = (0, 0)
G: Point = (4, 0)
A: Point = (2, 3)
B: Point = (1, 0.5)
C: Point = (3, 0.5)


def make_planner(tmp_path: Path) -> PrmPathPlanner:
    """
    A planner without samples, so a test can lay out the road map itself
    """

    map_file = tmp_path / "empty_grid.npy"
    np.save(map_file, np.zeros((10, 10)))
    planner = PrmPathPlanner(START, GOAL, map_file,
                             x_lim=MinMax(0, 10), y_lim=MinMax(0, 10),
                             n_samples=0)
    planner.path = []
    return planner


def set_road_map(planner: PrmPathPlanner, edges: list[tuple[Point, Point]]) -> None:
    """
    Replace the road map with S, G, A, B and C, joined by the given edges
    """

    planner.samples = [S, G, A, B, C]
    planner._adj = {i: [] for i in range(len(planner.samples))}
    for first, second in edges:
        distance = math.dist(first, second)
        planner._adj[planner.samples.index(first)].append(
            (planner.samples.index(second), distance))
        planner._adj[planner.samples.index(second)].append(
            (planner.samples.index(first), distance))
    planner.path = []


def test_dijkstra_prefers_fewer_meters_over_fewer_edges(tmp_path: Path) -> None:
    """
    S-A-G has 2 edges and is 7.21 m long; S-B-C-G has 3 edges and is 4.24 m, so the search takes
    the longer one in edges
    """

    planner = make_planner(tmp_path)
    set_road_map(planner, [(S, A), (A, G), (S, B), (B, C), (C, G)])

    planner._search_dijkstra()

    assert planner.path == [S, B, C, G]


def test_dijkstra_leaves_no_path_when_the_goal_is_unreachable(tmp_path: Path) -> None:
    """
    G, B and C are unreachable, so the search leaves the path empty
    """

    planner = make_planner(tmp_path)
    set_road_map(planner, [(S, A)])

    planner._search_dijkstra()

    assert planner.path == []
