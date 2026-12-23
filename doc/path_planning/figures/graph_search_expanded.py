"""
graph_search_expanded.py

Figure of the cells that Dijkstra's algorithm and A* expand on the map of the
A* simulation, and the path each one finds. Dijkstra's algorithm is the planner
of the repository, imported from src/. A* is computed here with the equations
of the section (diagonal moves cost sqrt(2), octile distance), because the
planner of the repository simplifies them (see "Limits" in the section)

Author: Shisato Yano
"""

import contextlib
import heapq
import io
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb

import figure_style as style

COMPONENTS = Path(__file__).absolute().parents[3] / "src" / "components"
for folder in ("state", "obstacle", "mapping/grid", "visualization", "common", "plan/dijkstra"):
    sys.path.append(str(COMPONENTS / folder))
from min_max import MinMax
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList
from binary_occupancy_grid import BinaryOccupancyGrid
from dijkstra_path_planner import DijkstraPathPlanner

# The map, the start and the goal of astar_path_planning.py
X_LIM, Y_LIM = MinMax(-5, 55), MinMax(-20, 25)
RESOLUTION = 0.5   # size of a cell [m]
CLEARANCE = 1.5    # margin added around the obstacles [m]
START, GOAL = (0, 0), (50, -10)  # [m]
MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1), (1, 1), (-1, -1), (1, -1), (-1, 1)]
WEIGHTS = (1.0, 1.5, 2.0, 3.0, 5.0)  # weights w of the table in the section


def to_cell(point_m: tuple[float, float]) -> tuple[int, int]:
    """Return the (column, row) of the cell that has a point [m], as the planners do"""

    return (int((point_m[0] - X_LIM.min_value()) / RESOLUTION),
            int((point_m[1] - Y_LIM.min_value()) / RESOLUTION))


def octile(cell: tuple[int, int], goal: tuple[int, int]) -> float:
    """Return the octile distance between two cells [cells], equation (5) of the section"""

    dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
    return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)


def astar(grid: np.ndarray, start: tuple[int, int], goal: tuple[int, int],
          weight: float = 1.0) -> tuple[list[tuple[int, int]], list[tuple[int, int]]]:
    """
    Search with A* as in "Algorithm" of the section
    grid: occupancy grid (rows x columns), 0 is a free cell
    start, goal: (column, row) of the start and goal cells
    weight: weight w of the heuristic in f = g + w h [-]
    Return the path and the expanded cells, both as lists of (column, row)
    """

    open_list = [(weight * octile(start, goal), start)]
    cost_so_far, came_from, expanded, closed = {start: 0.0}, {}, [], set()
    while open_list:
        _, current = heapq.heappop(open_list)
        # A cell pushed again with a lower cost leaves its older entry in the queue
        if current in closed:
            continue
        closed.add(current)
        expanded.append(current)
        if current == goal:
            path = [goal]
            while path[-1] != start:
                path.append(came_from[path[-1]])
            return path[::-1], expanded
        for dx, dy in MOVES:
            neighbor = (current[0] + dx, current[1] + dy)
            if not (0 <= neighbor[0] < grid.shape[1] and 0 <= neighbor[1] < grid.shape[0]
                    and grid[neighbor[1], neighbor[0]] == 0):
                continue
            cost = cost_so_far[current] + math.hypot(dx, dy)  # (1): 1 or sqrt(2)
            if neighbor not in cost_so_far or cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = cost
                came_from[neighbor] = current
                heapq.heappush(open_list, (cost + weight * octile(neighbor, goal), neighbor))  # (6)
    return [], expanded


def length_m(path: list[tuple[int, int]]) -> float:
    """Return the length of a path of cells [m], with diagonal moves counted as sqrt(2) cells"""

    return RESOLUTION * sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def draw(ax: plt.Axes, grid: np.ndarray, expanded: list[tuple[int, int]],
         path: list[tuple[int, int]], title: str) -> None:
    """Draw the map, the expanded cells and the path on an axes"""

    image = np.ones(grid.shape + (3,))
    image[grid == 0.75] = 0.82                      # clearance
    image[grid == 1.0] = to_rgb(style.OBSTACLE)
    for column, row in expanded:
        image[row, column] = 0.55 * np.ones(3) + 0.45 * np.array(to_rgb(style.ESTIMATE))
    ax.imshow(image, origin="lower", interpolation="nearest",
              extent=(X_LIM.min_value(), X_LIM.max_value(), Y_LIM.min_value(), Y_LIM.max_value()))
    centers = np.array(path) * RESOLUTION + RESOLUTION / 2 + np.array([X_LIM.min_value(), Y_LIM.min_value()])
    ax.plot(centers[:, 0], centers[:, 1], color=style.VEHICLE, linewidth=2.2)
    ax.plot(*centers[0], "o", color=style.VEHICLE, markersize=6)
    ax.plot(*centers[-1], "*", color=style.ERROR, markersize=13)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_title(title)


# The planner writes its map and path files, so they go to a temporary folder
with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
    map_path = folder + "/map.json"
    occupancy_grid = BinaryOccupancyGrid(X_LIM, Y_LIM, resolution=RESOLUTION, clearance=CLEARANCE,
                                         map_path=map_path)
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=10.0, y_m=15.0), length_m=10, width_m=8))
    obstacles.add_obstacle(Obstacle(State(x_m=40.0, y_m=0.0), length_m=2, width_m=10))
    occupancy_grid.add_object(obstacles)
    occupancy_grid.save_map()
    dijkstra = DijkstraPathPlanner(START, GOAL, map_path, x_lim=X_LIM, y_lim=Y_LIM,
                                   path_filename=folder + "/path.json")

grid = dijkstra.grid
astar_path, astar_expanded = astar(grid, to_cell(START), to_cell(GOAL))

# Numbers quoted in the text
FREE_CELLS = int((grid == 0).sum())
EXPANDED_DIJKSTRA = len(set(dijkstra.explored_nodes))
EXPANDED_ASTAR = len(astar_expanded)
LENGTH_DIJKSTRA_M = length_m(dijkstra.path)
LENGTH_ASTAR_M = length_m(astar_path)
# Weighted A*: weight -> (expanded cells, length of the path [m])
WEIGHTED = {}
for weight in WEIGHTS:
    weighted_path, weighted_expanded = astar(grid, to_cell(START), to_cell(GOAL), weight)
    WEIGHTED[weight] = (len(weighted_expanded), length_m(weighted_path))

fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.9), sharey=True)
draw(axes[0], grid, dijkstra.explored_nodes, dijkstra.path,
     f"Dijkstra: {EXPANDED_DIJKSTRA} cells expanded")
draw(axes[1], grid, astar_expanded, astar_path, f"A*: {EXPANDED_ASTAR} cells expanded")
axes[0].set_ylabel("y [m]")
fig.tight_layout()

if __name__ == "__main__":
    print(f"free cells: {FREE_CELLS}")
    print(f"Dijkstra: {EXPANDED_DIJKSTRA} cells, {LENGTH_DIJKSTRA_M:.2f} m")
    print(f"A*:       {EXPANDED_ASTAR} cells, {LENGTH_ASTAR_M:.2f} m")
    for weight, (cells, length) in WEIGHTED.items():
        print(f"weighted A*, w = {weight}: {cells} cells, {length:.2f} m")
