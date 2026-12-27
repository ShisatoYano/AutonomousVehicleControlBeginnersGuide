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
import numpy as np
import pytest

from conftest import rectangles_overlap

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


def test_vehicle_drives_past_new_obstacle_without_overlap(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    obstacles = []
    poses = []  # (x[m], y[m], body outline)

    class RecordedObstacle(dstar_path_planning.Obstacle):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            obstacles.append(self)

    original_update = dstar_path_planning.FourWheelsVehicle.update

    def recorded_update(vehicle, time_s: float) -> None:
        original_update(vehicle, time_s)
        state = vehicle.state
        outline = vehicle.body.transformed_outline(state.x_y_yaw(), 0.0).T
        poses.append((state.get_x_m(), state.get_y_m(), outline))

    monkeypatch.setattr(dstar_path_planning, "Obstacle", RecordedObstacle)
    monkeypatch.setattr(dstar_path_planning.FourWheelsVehicle, "update", recorded_update)
    monkeypatch.setattr(dstar_path_planning, "show_plot", False)
    monkeypatch.setattr(dstar_path_planning, "output_dir", str(tmp_path))

    dstar_path_planning.main()

    # the obstacle on the initial path is created after the two static ones
    new_obstacle = obstacles[-1]
    assert max(x_m for x_m, _, _ in poses) > new_obstacle.state.get_x_m() + new_obstacle.length_m

    # the obstacle is drawn only after the course switch, so the check in conftest.py
    # can't see it before that: check every pose here
    obstacle_outline = np.column_stack(new_obstacle.vertex_xy())
    for x_m, y_m, vehicle_outline in poses:
        assert not rectangles_overlap(vehicle_outline, obstacle_outline), \
            f"vehicle at ({x_m:.1f}, {y_m:.1f}) overlaps the new obstacle"
