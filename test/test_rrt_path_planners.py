"""
Unit test of RrtPathPlanner, RrtStarPathPlanner and RrtStarBidirectionalPathPlanner on a small grid with a wall

Author: Mohammed Shoaib Choudry
"""

import math
import sys
from pathlib import Path
from typing import Any

import numpy as np
import numpy.typing as npt
import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/components/plan/rrt")
sys.path.append(abs_dir_path + "/../src/components/plan/rrt_star")
sys.path.append(abs_dir_path + "/../src/components/plan/rrt_star_bidirectional")
sys.path.append(abs_dir_path + "/../src/components/visualization")
from rrt_path_planner import RrtPathPlanner
from rrt_star_path_planner import RrtStarPathPlanner
from rrt_star_bidirectional_path_planner import RrtStarBidirectionalPathPlanner
from min_max import MinMax

# The planners run the search in their constructor, so each test writes the
# grid to pytest's tmp_path and reads planner.path, the full path. The saved
# file keeps only 20 points for the spline, and its straight segments can cut
# corners. No plot is drawn.
# Every cell is 1 m wide and the map starts at 0 m, so the cell that contains
# the point (x, y) is grid[int(y), int(x)].
PLANNERS = [RrtPathPlanner, RrtStarPathPlanner]

START = (1.5, 1.5)
GOAL = (8.5, 1.5)
# Sampling step for the collision check of the tests, much finer than the
# planners' own check (20 samples per segment of up to 1 m)
CHECK_STEP_M = 0.001
# RRT* runs all iterations, so keep them few. They are enough to find and shorten a path on this grid.
MAX_ITERATIONS = 500
STEP_SIZE_M = 0.5


def wall_grid() -> npt.NDArray[np.float64]:
    """Return a 10 x 10 grid with a wall at x = 4 m that leaves a gap at the top (y = 8 m to 10 m)."""
    grid = np.zeros((10, 10))
    grid[0:8, 4] = 1
    return grid


def run_planner(planner_class: type, grid: npt.NDArray[np.float64],
                tmp_path: Path, start: tuple[float, float] = START,
                **options: bool) -> Any:
    """Run the planner from start to GOAL on the grid and return the planner."""
    map_file = tmp_path / "grid.npy"
    np.save(map_file, grid)

    rows, cols = grid.shape
    return planner_class(start, GOAL, str(map_file),
                         x_lim=MinMax(0, cols), y_lim=MinMax(0, rows),
                         path_filename=str(tmp_path / "path.json"), gif_name=None,
                         max_iterations=MAX_ITERATIONS, step_size=STEP_SIZE_M, **options)


def plan(planner_class: type, grid: npt.NDArray[np.float64],
         tmp_path: Path) -> list[tuple[float, float]]:
    """Run the planner from START to GOAL on the grid and return planner.path."""
    planner = run_planner(planner_class, grid, tmp_path)
    return [(float(x), float(y)) for x, y in planner.path]


def path_length(path: list[tuple[float, float]]) -> float:
    """Return the sum of the segment lengths of the path [m]."""
    return sum(math.dist(point1, point2) for point1, point2 in zip(path, path[1:]))


def segment_is_free(grid: npt.NDArray[np.float64], point1: tuple[float, float],
                    point2: tuple[float, float]) -> bool:
    """Sample the segment every CHECK_STEP_M and check that every sample is in a free cell inside the grid."""
    length_m = np.hypot(point2[0] - point1[0], point2[1] - point1[1])
    num_samples = max(int(np.ceil(length_m / CHECK_STEP_M)), 1)
    rows, cols = grid.shape
    for t in np.linspace(0.0, 1.0, num_samples + 1):
        x = point1[0] + t * (point2[0] - point1[0])
        y = point1[1] + t * (point2[1] - point1[1])
        if not (0.0 <= x < cols and 0.0 <= y < rows):
            return False
        if grid[int(y), int(x)] != 0:
            return False
    return True


def test_straight_line_from_start_to_goal_hits_the_wall() -> None:
    # Makes sure the tests below are not trivial: the planners have to go
    # around the wall, and the test's own check sees the wall.
    assert not segment_is_free(wall_grid(), START, GOAL)


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_path_starts_at_the_start_and_ends_at_the_goal(planner_class: type, tmp_path: Path) -> None:
    np.random.seed(0)

    path = plan(planner_class, wall_grid(), tmp_path)

    assert path[0] == START
    assert path[-1] == GOAL


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_every_segment_of_the_path_is_collision_free(planner_class: type, tmp_path: Path) -> None:
    np.random.seed(0)
    grid = wall_grid()

    path = plan(planner_class, grid, tmp_path)

    assert len(path) > 2  # the path cannot be one straight segment through the wall
    for point1, point2 in zip(path, path[1:]):
        assert segment_is_free(grid, point1, point2), f"segment {point1} -> {point2} enters an obstacle"


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_rrt_star_shortens_the_first_path(seed: int, tmp_path: Path) -> None:
    grid = wall_grid()

    np.random.seed(seed)
    first = run_planner(RrtStarPathPlanner, grid, tmp_path, stop_at_first_solution=True)
    np.random.seed(seed)
    final = run_planner(RrtStarPathPlanner, grid, tmp_path, stop_at_first_solution=False)

    # Both runs draw the same samples, so the full run finds the same first
    # path. With these seeds the later samples make it strictly shorter.
    assert final.path_history[0][2] == first.path
    assert path_length(final.path) < path_length(first.path)
    for planner in (first, final):
        assert planner.path[0] == START
        assert planner.path[-1] == GOAL
        for point1, point2 in zip(planner.path, planner.path[1:]):
            assert planner.line_collision_check(point1, point2)


def test_rrt_star_returns_the_shortest_path_in_the_final_tree(tmp_path: Path) -> None:
    np.random.seed(0)
    planner = run_planner(RrtStarPathPlanner, wall_grid(), tmp_path)

    # Rewiring lowers the costs of nodes that were connected to the goal long
    # before. Follow the final tree from every node near the goal back to the
    # start, to see that the planner didn't keep an old cost.
    parent = {child: node for node, child in planner.tree_edges if child != GOAL}
    lengths = []
    for node in parent:
        if math.dist(node, GOAL) < 2 * STEP_SIZE_M and planner.line_collision_check(node, GOAL):
            path = [GOAL, node]
            while path[-1] != START:
                path.append(parent[path[-1]])
            lengths.append(path_length(path))

    assert path_length(planner.path) == pytest.approx(min(lengths))
    assert planner.path_history[-1][1] == pytest.approx(min(lengths))


@pytest.mark.parametrize("stop_at_first_solution", [True, False])
def test_rrt_star_goes_straight_to_a_goal_next_to_the_start(stop_at_first_solution: bool, tmp_path: Path) -> None:
    # The start is within two steps of the goal, so it can be connected to the goal directly
    start = (GOAL[0] - 1.8 * STEP_SIZE_M, GOAL[1])

    np.random.seed(0)
    planner = run_planner(RrtStarPathPlanner, np.zeros((10, 10)), tmp_path, start=start,
                          stop_at_first_solution=stop_at_first_solution)

    assert planner.path == [start, GOAL]


def test_rrt_star_does_not_connect_to_the_goal_through_a_wall(tmp_path: Path) -> None:
    # Walls on all four sides of the goal cell, so the goal can't be reached. The start is in the free
    # cell diagonally next to it: nodes get close to the goal, but the way there cuts a wall.
    grid = np.zeros((10, 10))
    grid[[0, 2], 8] = 1
    grid[1, [7, 9]] = 1

    np.random.seed(0)
    planner = run_planner(RrtStarPathPlanner, grid, tmp_path, start=(7.5, 2.5))

    assert GOAL not in planner.path


# With these seeds the two trees meet at two different nodes, and before #522
# the joined path skipped the node of the second tree: it went to that node's
# parent through a segment that was never checked and that crosses the wall.
@pytest.mark.parametrize("seed", [1, 8, 10])
def test_bidirectional_rrt_star_path_uses_only_checked_segments(seed: int, tmp_path: Path) -> None:
    np.random.seed(seed)
    planner = run_planner(RrtStarBidirectionalPathPlanner, wall_grid(), tmp_path)

    assert planner.path[0] == START
    assert planner.path[-1] == GOAL
    for point1, point2 in zip(planner.path, planner.path[1:]):
        assert planner.line_collision_check(point1, point2), f"segment {point1} -> {point2} enters an obstacle"
