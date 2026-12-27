"""
dstar_repair.py

Cells processed by replan() and by a new search on the changed map in the
scenario of dstar_path_planning.py. Both searches start at the vehicle's cell
when the obstacle is detected and use the repository's DStarPathPlanner.

Author: Lenin Mookiah
"""

import contextlib
import io
import sys
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import to_rgb

import figure_style as style

COMPONENTS = Path(__file__).absolute().parents[3] / "src" / "components"
COMPONENT_FOLDERS = (
    "state", "obstacle", "mapping/grid", "visualization", "common", "plan/dstar"
)
for folder in COMPONENT_FOLDERS:
    sys.path.append(str(COMPONENTS / folder))
from binary_occupancy_grid import BinaryOccupancyGrid
from dstar_path_planner import DStarPathPlanner, _Tag
from min_max import MinMax
from obstacle import Obstacle
from obstacle_list import ObstacleList
from state import State

# The map, start, goal and new obstacle of dstar_path_planning.py
X_LIM, Y_LIM = MinMax(-5, 55), MinMax(-20, 25)
RESOLUTION = 0.5  # size of a cell [m]
CLEARANCE = 1.5  # margin added around the static and new obstacles [m]
START, GOAL = (0, 0), (50, -10)  # [m]
DYNAMIC_HALF_WIDTH = 1.5  # [m]
DYNAMIC_HALF_HEIGHT = 5.0  # [m]
# Equivalent path costs can differ slightly when their float sums use another order.
KEY_TOLERANCE = 1e-9


def obstacle_cells(planner: DStarPathPlanner, center_x: float, center_y: float,
                   clearance_m: float) -> list[tuple[int, int]]:
    """
    Return the dynamic-obstacle cells as (row, column), matching the simulation.

    center_x, center_y: Center of the obstacle [m]
    clearance_m: Margin added to the half width and the half height [m]
    """

    half_width = DYNAMIC_HALF_WIDTH + clearance_m
    half_height = DYNAMIC_HALF_HEIGHT + clearance_m
    cells = []
    for world_x in np.arange(center_x - half_width, center_x + half_width,
                             planner.resolution):
        for world_y in np.arange(center_y - half_height, center_y + half_height,
                                 planner.resolution):
            row = int((world_y - planner.y_range[0]) / planner.resolution)
            column = int((world_x - planner.x_range[0]) / planner.resolution)
            if 0 <= row < planner.rows and 0 <= column < planner.cols:
                cells.append((row, column))
    return cells


def path_cost(path: list[tuple[int, int]]) -> float:
    """Return a grid path's cost [cells], with the move costs used by D*."""

    return sum(
        1.414 if abs(x_2 - x_1) + abs(y_2 - y_1) == 2 else 1.0
        for (x_1, y_1), (x_2, y_2) in zip(path, path[1:])
    )


def measured_replan(
        planner: DStarPathPlanner,
        current: tuple[int, int],
) -> tuple[list[tuple[int, int]], int, float]:
    """Replan and measure pops that do not use the smallest current OPEN key."""

    original_process_state = planner._process_state
    out_of_order_pops = 0
    largest_key_excess = 0.0

    def process_state() -> float:
        nonlocal out_of_order_pops, largest_key_excess
        open_keys = planner.k[planner.tag == _Tag.OPEN]
        smallest_key = float(np.min(open_keys)) if open_keys.size else -1.0
        popped_key = original_process_state()
        if popped_key != -1 and popped_key > smallest_key + KEY_TOLERANCE:
            out_of_order_pops += 1
            largest_key_excess = max(
                largest_key_excess, popped_key - smallest_key
            )
        return popped_key

    planner._process_state = process_state
    try:
        path = planner.replan(current_pos_idx=current)
    finally:
        planner._process_state = original_process_state
    return path, out_of_order_pops, largest_key_excess


def draw(ax: plt.Axes, grid: np.ndarray, processed: list[tuple[int, int]],
         path: list[tuple[int, int]], current: tuple[int, int], title: str) -> None:
    """Draw the changed map, processed cells and path on an axes."""

    image = np.ones(grid.shape + (3,))
    image[grid == 0.75] = 0.82
    for column, row in processed:
        if grid[row, column] == 0:
            image[row, column] = (
                0.55 * np.ones(3) + 0.45 * np.array(to_rgb(style.ESTIMATE))
            )
    image[grid == 1.0] = to_rgb(style.OBSTACLE)
    ax.imshow(
        image,
        origin="lower",
        interpolation="nearest",
        extent=(X_LIM.min_value(), X_LIM.max_value(),
                Y_LIM.min_value(), Y_LIM.max_value()),
    )

    centers = (
        np.asarray(path) * RESOLUTION
        + RESOLUTION / 2
        + np.array([X_LIM.min_value(), Y_LIM.min_value()])
    )
    current_center = (
        np.asarray(current) * RESOLUTION
        + RESOLUTION / 2
        + np.array([X_LIM.min_value(), Y_LIM.min_value()])
    )
    ax.plot(centers[:, 0], centers[:, 1], color=style.VEHICLE, linewidth=2.2)
    ax.plot(*current_center, "o", color=style.VEHICLE, markersize=6)
    ax.plot(*centers[-1], "*", color=style.ERROR, markersize=13)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_title(title)


# The planners write map files, so keep them in a temporary folder.
with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
    map_path = str(Path(folder) / "map.json")
    occupancy_grid = BinaryOccupancyGrid(
        X_LIM, Y_LIM, resolution=RESOLUTION, clearance=CLEARANCE, map_path=map_path
    )
    obstacles = ObstacleList()
    obstacles.add_obstacle(
        Obstacle(State(x_m=10.0, y_m=15.0), length_m=10, width_m=8)
    )
    obstacles.add_obstacle(
        Obstacle(State(x_m=40.0, y_m=0.0), length_m=2, width_m=10)
    )
    occupancy_grid.add_object(obstacles)
    occupancy_grid.save_map()

    planner = DStarPathPlanner(START, GOAL, map_path, x_lim=X_LIM, y_lim=Y_LIM)
    default_initial_processed = len(planner.explored_nodes)
    initial_path = list(planner.path)
    block_index = len(initial_path) * 4 // 10
    block_column, block_row = initial_path[block_index]
    block_x = planner.x_range[0] + block_column * planner.resolution
    block_y = planner.y_range[0] + block_row * planner.resolution
    new_obstacle = obstacle_cells(planner, block_x, block_y, CLEARANCE)
    vehicle_step = max(1, block_index // 2)
    current_column, current_row = initial_path[vehicle_step]
    current_row_column = (current_row, current_column)

    static_grid = planner.grid.copy()
    planner.update_obstacles(new_obstacle)
    repair_path, out_of_order_pops, largest_key_excess = measured_replan(
        planner, current_row_column
    )
    repair_processed = list(planner.replan_explored_nodes)
    changed_grid = planner.grid.copy()

    changed_map_path = str(Path(folder) / "changed_map.npy")
    np.save(changed_map_path, changed_grid)
    current_world = (
        planner.x_range[0] + current_column * planner.resolution,
        planner.y_range[0] + current_row * planner.resolution,
    )
    new_planner = DStarPathPlanner(
        current_world, GOAL, changed_map_path, x_lim=X_LIM, y_lim=Y_LIM
    )
    new_path = list(new_planner.path)
    new_processed = list(new_planner.explored_nodes)

    no_update_planner = DStarPathPlanner(
        START, GOAL, map_path, x_lim=X_LIM, y_lim=Y_LIM
    )
    no_update_planner.replan(current_pos_idx=current_row_column)
    no_update_processed = len(no_update_planner.replan_explored_nodes)

    zero_planner = DStarPathPlanner(
        START, GOAL, map_path, x_lim=X_LIM, y_lim=Y_LIM, heuristic_weight=0
    )
    zero_initial_processed = len(zero_planner.explored_nodes)
    zero_planner.update_obstacles(new_obstacle)
    zero_planner.replan(current_pos_idx=current_row_column)
    zero_replan_processed = len(zero_planner.replan_explored_nodes)

    zero_new_planner = DStarPathPlanner(
        current_world, GOAL, changed_map_path, x_lim=X_LIM, y_lim=Y_LIM,
        heuristic_weight=0,
    )
    zero_new_processed = len(zero_new_planner.explored_nodes)

REPAIR_PROCESSED = len(repair_processed)
NEW_PROCESSED = len(new_processed)
REPAIR_COST = path_cost(repair_path)
NEW_COST = path_cost(new_path)
DEFAULT_INITIAL_PROCESSED = default_initial_processed
OUT_OF_ORDER_POPS = out_of_order_pops
LARGEST_KEY_EXCESS = largest_key_excess
NO_UPDATE_PROCESSED = no_update_processed
ZERO_INITIAL_PROCESSED = zero_initial_processed
ZERO_REPLAN_PROCESSED = zero_replan_processed
ZERO_NEW_PROCESSED = zero_new_processed

# For drawing only: show the new obstacle's margin like the static ones (0.75).
drawn_grid = changed_grid.copy()
rows, columns = zip(*new_obstacle)
drawn_grid[rows, columns] = np.maximum(static_grid[rows, columns], 0.75)
rows, columns = zip(*obstacle_cells(planner, block_x, block_y, clearance_m=0.0))
drawn_grid[rows, columns] = 1.0

fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.9), sharey=True)
current_column_row = (current_column, current_row)
draw(
    axes[0], drawn_grid, repair_processed, repair_path, current_column_row,
    f"replan(): {REPAIR_PROCESSED} processed, cost {REPAIR_COST:.2f} cells",
)
draw(
    axes[1], drawn_grid, new_processed, new_path, current_column_row,
    f"New search: {NEW_PROCESSED} processed, cost {NEW_COST:.2f} cells",
)
axes[0].set_ylabel("y [m]")
fig.tight_layout()

if __name__ == "__main__":
    print(
        f"default initial search: {DEFAULT_INITIAL_PROCESSED} processed"
    )
    print(
        f"replan after update:    {REPAIR_PROCESSED} processed, "
        f"cost {REPAIR_COST:.2f} cells"
    )
    print(
        f"out-of-order pops:      {OUT_OF_ORDER_POPS}, "
        f"largest k excess {LARGEST_KEY_EXCESS:.2f} cells"
    )
    print(f"replan without update:  {NO_UPDATE_PROCESSED} processed")
    print(
        f"new default search:     {NEW_PROCESSED} processed, "
        f"cost {NEW_COST:.2f} cells"
    )
    print(f"weight 0 initial:       {ZERO_INITIAL_PROCESSED} processed")
    print(f"weight 0 replan:        {ZERO_REPLAN_PROCESSED} processed")
    print(f"weight 0 new search:    {ZERO_NEW_PROCESSED} processed")
