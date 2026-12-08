"""
Unit test of RrtPathPlanner and RrtStarPathPlanner on a small grid with a wall

Author: Mohammed Shoaib Choudry
"""

import sys
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/components/plan/rrt")
sys.path.append(abs_dir_path + "/../src/components/plan/rrt_star")
sys.path.append(abs_dir_path + "/../src/components/visualization")
from rrt_path_planner import RrtPathPlanner
from rrt_star_path_planner import RrtStarPathPlanner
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


def wall_grid() -> npt.NDArray[np.float64]:
    """Return a 10 x 10 grid with a wall at x = 4 m that leaves a gap at the top (y = 8 m to 10 m)."""
    grid = np.zeros((10, 10))
    grid[0:8, 4] = 1
    return grid


def plan(planner_class: type, grid: npt.NDArray[np.float64],
         tmp_path: Path) -> list[tuple[float, float]]:
    """Run the planner from START to GOAL on the grid and return planner.path."""
    map_file = tmp_path / "grid.npy"
    np.save(map_file, grid)

    rows, cols = grid.shape
    planner = planner_class(START, GOAL, str(map_file),
                            x_lim=MinMax(0, cols), y_lim=MinMax(0, rows),
                            path_filename=str(tmp_path / "path.json"), gif_name=None)
    return [(float(x), float(y)) for x, y in planner.path]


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
