"""
test_rrt_line_collision_check.py

Author: Lenin Mookiah
"""

import sys
from pathlib import Path
from typing import Any

import numpy as np
import pytest

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/components/plan/rrt")
sys.path.append(abs_dir_path + "/../src/components/plan/rrt_star")
sys.path.append(abs_dir_path + "/../src/components/plan/rrt_star_bidirectional")
sys.path.append(abs_dir_path + "/../src/components/plan/informed_rrt_star")
from rrt_path_planner import RrtPathPlanner
from rrt_star_path_planner import RrtStarPathPlanner
from rrt_star_bidirectional_path_planner import RrtStarBidirectionalPathPlanner
from informed_rrt_star_path_planner import InformedRrtStarPathPlanner


PLANNERS = [
    RrtPathPlanner,
    RrtStarPathPlanner,
    RrtStarBidirectionalPathPlanner,
    InformedRrtStarPathPlanner,
]


def make_planner(planner_class: type) -> Any:
    """Return a planner with a 1 m grid without running its search."""
    grid = np.zeros((12, 22))
    grid[4, 4] = 1
    grid[10, 10] = 1
    x_min, x_max = 0.0, float(grid.shape[1])
    y_min, y_max = 0.0, float(grid.shape[0])

    planner = object.__new__(planner_class)
    planner.grid = grid
    planner.resolution = (x_max - x_min) / planner.grid.shape[1]
    planner.x_range = np.arange(x_min, x_max, planner.resolution)
    planner.y_range = np.arange(y_min, y_max, planner.resolution)
    return planner


@pytest.mark.parametrize("planner_class", PLANNERS)
@pytest.mark.parametrize(
    ("point1", "point2"),
    [
        ((5.0, 5.0), (7.0, 7.0)),
        ((7.0, 7.0), (5.0, 5.0)),
        ((5.0, 4.5), (6.5, 4.5)),
        ((6.5, 4.5), (5.0, 4.5)),
    ],
)
def test_line_collision_check_is_symmetric_at_border_endpoints(
        planner_class: type, point1: tuple[float, float],
        point2: tuple[float, float]) -> None:
    planner = make_planner(planner_class)

    # The diagonal touches cells {(5, 5), (6, 5), (5, 6), (6, 6),
    # (7, 6), (6, 7), (7, 7)} in either direction. The horizontal segment
    # touches {(5, 4), (6, 4)} in either direction. Neither set contains the
    # occupied cell (4, 4), so all four hand-worked cases are collision-free.
    assert planner.line_collision_check(point1, point2)


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_finds_a_corner_cut(planner_class: type) -> None:
    planner = make_planner(planner_class)

    # The occupied cell is x in [10, 11), y in [10, 11). Along this segment,
    # y = 9.46 + 0.05x, so it enters the cell at (10.8, 10.0) and leaves at
    # (11.0, 10.01). The old 21 points are (0.75 + i, 9.4975 + 0.05i):
    # i = 10 is (10.75, 9.9975), just below the cell, and i = 11 is
    # (11.75, 10.0475), beyond it. Thus the expected collision is worked out
    # from the grid geometry rather than from the collision-checking code.
    point1 = (0.75, 9.4975)
    point2 = (20.75, 10.4975)

    assert not planner.line_collision_check(point1, point2)
    assert not planner.line_collision_check(point2, point1)


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_finds_a_one_millimeter_corner_graze(
        planner_class: type) -> None:
    planner = make_planner(planner_class)

    # This line is y = -x + 21.999. In the occupied cell it runs only from
    # (10.999, 11.0) to (11.0, 10.999), a roughly 1.4 mm diagonal piece.
    # With endpoints (10.1, 11.899) and (12.0, 9.999), the old 21 points
    # nearest this piece are at x = 10.955 and x = 11.05, so both miss it.
    assert not planner.line_collision_check((10.1, 11.899), (12.0, 9.999))


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_blocks_an_exact_corner_touch(
        planner_class: type) -> None:
    planner = make_planner(planner_class)

    # y = -x + 20 touches the occupied cell only at its (10, 10) corner.
    point1 = (8.5, 11.5)
    point2 = (11.5, 8.5)
    assert not planner.line_collision_check(point1, point2)
    assert not planner.line_collision_check(point2, point1)


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_keeps_segments_next_to_the_cell_free(
        planner_class: type) -> None:
    planner = make_planner(planner_class)

    # y = -x + 19.999 passes 1 mm below or left of the (10, 10) corner.
    assert planner.line_collision_check((8.5, 11.499), (11.499, 8.5))
    # The segment stays in the column immediately left of the occupied cell.
    assert planner.line_collision_check((9.5, 0.5), (9.5, 11.5))


@pytest.mark.parametrize("planner_class", PLANNERS)
@pytest.mark.parametrize(
    ("point1", "point2"),
    [
        ((10.5, 9.5), (10.5, 11.5)),  # dx = 0
        ((9.5, 10.5), (11.5, 10.5)),  # dy = 0
    ],
)
def test_line_collision_check_blocks_axis_parallel_crossings(
        planner_class: type, point1: tuple[float, float],
        point2: tuple[float, float]) -> None:
    planner = make_planner(planner_class)

    assert not planner.line_collision_check(point1, point2)


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_accepts_a_free_zero_length_segment(planner_class: type) -> None:
    planner = make_planner(planner_class)

    assert planner.line_collision_check((2.25, 2.25), (2.25, 2.25))


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_blocks_an_occupied_zero_length_segment(
        planner_class: type) -> None:
    planner = make_planner(planner_class)

    assert not planner.line_collision_check((10.5, 10.5), (10.5, 10.5))


@pytest.mark.parametrize("planner_class", PLANNERS)
def test_line_collision_check_blocks_a_segment_ending_outside_the_grid(
        planner_class: type) -> None:
    planner = make_planner(planner_class)

    assert not planner.line_collision_check((2.25, 2.25), (22.25, 2.25))
