"""
Test of D* path planning simulation

Verifies both the initial search and the incremental replanning
after dynamic obstacles are injected.
"""

import heapq
import json
import math
from pathlib import Path
import sys
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_planning/dstar_path_planning")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/dstar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/common")
import dstar_path_planning
from dstar_path_planner import DStarPathPlanner
from min_max import MinMax


ISSUE_GRID = [
    [0, 0, 0, 0],
    [0, 0, 1, 0],
    [0, 1, 1, 1],
    [0, 0, 0, 0],
]


def _make_planner(tmp_path: Path, grid: list[list[int]]) -> DStarPathPlanner:
    """Create a plot-free planner for a square grid, corner to corner."""
    map_file = tmp_path / "map.json"
    map_file.write_text(json.dumps(grid), encoding="utf-8")
    size = len(grid)
    return DStarPathPlanner(
        (0, 0),
        (size - 1, size - 1),
        str(map_file),
        MinMax(0, size),
        MinMax(0, size),
    )


def _dijkstra_cost(grid: list[list[int]]) -> float:
    """Compute the shortest 8-neighbour cost independently of D*."""
    rows = len(grid)
    cols = len(grid[0])
    goal = (rows - 1, cols - 1)
    queue = [(0.0, (0, 0))]
    costs = {(0, 0): 0.0}
    neighbours = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, 1.414), (1, -1, 1.414),
        (-1, 1, 1.414), (1, 1, 1.414),
    ]
    while queue:
        cost, (row, col) = heapq.heappop(queue)
        if cost != costs[(row, col)]:
            continue
        if (row, col) == goal:
            return cost
        for delta_col, delta_row, step_cost in neighbours:
            next_row = row + delta_row
            next_col = col + delta_col
            if not (0 <= next_row < rows and 0 <= next_col < cols):
                continue
            if grid[next_row][next_col] != 0:
                continue
            next_cost = cost + step_cost
            cell = (next_row, next_col)
            if next_cost < costs.get(cell, math.inf):
                costs[cell] = next_cost
                heapq.heappush(queue, (next_cost, cell))
    return math.inf


def _path_cost(path: list[tuple[int, int]]) -> float:
    """Return the 8-neighbour cost of a path stored as (column, row)."""
    return sum(
        1.414 if abs(x2 - x1) + abs(y2 - y1) == 2 else 1.0
        for (x1, y1), (x2, y2) in zip(path, path[1:])
    )


@pytest.mark.parametrize("start", [(-0.5, 0.5), (0.5, -0.5), (4.5, 0.5), (0.5, 4.5)])
def test_out_of_bounds_start_raises_value_error(
        tmp_path: Path, start: tuple[float, float]) -> None:
    map_file = tmp_path / "map.json"
    map_file.write_text(json.dumps([[0, 0, 0, 0]] * 4), encoding="utf-8")

    with pytest.raises(ValueError):
        DStarPathPlanner(start, (3.5, 3.5), str(map_file),
                         MinMax(0, 4), MinMax(0, 4))


def test_start_inside_map_maps_to_first_cell(tmp_path: Path) -> None:
    map_file = tmp_path / "map.json"
    map_file.write_text(json.dumps([[0, 0, 0, 0]] * 4), encoding="utf-8")

    planner = DStarPathPlanner((0.5, 0.5), (3.5, 3.5), str(map_file),
                               MinMax(0, 4), MinMax(0, 4))

    assert planner.start_idx == (0, 0)


def test_initial_search_returns_expected_issue_path(tmp_path: Path) -> None:
    planner = _make_planner(tmp_path, ISSUE_GRID)

    assert planner.path == [
        (0, 0), (0, 1), (0, 2), (1, 3), (2, 3), (3, 3),
    ]


def test_replan_returns_empty_when_obstacles_cut_off_start(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    planner = _make_planner(tmp_path, ISSUE_GRID)
    planner.update_obstacles([(1, 0), (3, 1)])
    original_process_state = planner._process_state
    process_calls = 0

    def bounded_process_state() -> float:
        nonlocal process_calls
        process_calls += 1
        if process_calls > 10_000:
            pytest.fail("replan exceeded 10,000 state-processing steps")
        return original_process_state()

    monkeypatch.setattr(planner, "_process_state", bounded_process_state)

    assert planner.replan() == []


def test_replan_detour_cost_matches_dijkstra(tmp_path: Path) -> None:
    grid = [[0] * 5 for _ in range(5)]
    planner = _make_planner(tmp_path, grid)
    planner.update_obstacles([(2, 2)])

    replanned_path = planner.replan()
    grid[2][2] = 1

    assert replanned_path
    assert _path_cost(replanned_path) == pytest.approx(_dijkstra_cost(grid))


def test_simulation(tmp_path):
    dstar_path_planning.show_plot = False
    dstar_path_planning.output_dir = str(tmp_path)

    dstar_path_planning.main()

    assert (tmp_path / "map.json").exists()
    assert (tmp_path / "path.json").exists()
