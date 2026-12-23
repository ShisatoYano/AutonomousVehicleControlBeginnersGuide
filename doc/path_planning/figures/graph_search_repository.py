"""
graph_search_repository.py

Figure of the paths that the A* planner of the repository finds with the
weights 1 and 5, on top of the shortest path found by the Dijkstra planner, for
a goal behind the first obstacle of the A* simulation. Both planners are
imported from src/. It shows what the simplifications of the A* planner (every
move costs 1, Manhattan distance) can cost

Author: Shisato Yano
"""

import contextlib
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
for folder in ("state", "obstacle", "mapping/grid", "visualization", "common", "plan/astar", "plan/dijkstra"):
    sys.path.append(str(COMPONENTS / folder))
from min_max import MinMax
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList
from binary_occupancy_grid import BinaryOccupancyGrid
from astar_path_planner import AStarPathPlanner
from dijkstra_path_planner import DijkstraPathPlanner

# The map and the start of astar_path_planning.py
X_LIM, Y_LIM = MinMax(-5, 55), MinMax(-20, 25)
RESOLUTION = 0.5   # size of a cell [m]
CLEARANCE = 1.5    # margin added around the obstacles [m]
START = (0, 0)     # [m]
GOAL_SIMULATION = (50, -10)  # goal of the simulation [m]
GOAL_BEHIND = (11.5, 24.5)   # goal behind the first obstacle [m], drawn in the figure
SIMULATION_WEIGHT = 5.0      # weight w that astar_path_planning.py passes to the planner


def length_m(path: list[tuple[int, int]]) -> float:
    """Return the length of a path of cells [m], with diagonal moves counted as sqrt(2) cells"""

    return RESOLUTION * sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def centers_m(path: list[tuple[int, int]]) -> np.ndarray:
    """Return the centers of the cells of a path [m], as an array (n x 2)"""

    return np.array(path) * RESOLUTION + RESOLUTION / 2 + np.array([X_LIM.min_value(), Y_LIM.min_value()])


# Numbers quoted in the text: (goal, planner) -> (expanded cells, length of the path [m])
RESULTS = {}
planners = {}
# The planners write their map and path files, so they go to a temporary folder
with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
    map_path = folder + "/map.json"
    occupancy_grid = BinaryOccupancyGrid(X_LIM, Y_LIM, resolution=RESOLUTION, clearance=CLEARANCE,
                                         map_path=map_path)
    obstacles = ObstacleList()
    obstacles.add_obstacle(Obstacle(State(x_m=10.0, y_m=15.0), length_m=10, width_m=8))
    obstacles.add_obstacle(Obstacle(State(x_m=40.0, y_m=0.0), length_m=2, width_m=10))
    occupancy_grid.add_object(obstacles)
    occupancy_grid.save_map()
    files = dict(x_lim=X_LIM, y_lim=Y_LIM, path_filename=folder + "/path.json")
    for goal in (GOAL_SIMULATION, GOAL_BEHIND):
        planners[goal, "dijkstra"] = DijkstraPathPlanner(START, goal, map_path, **files)
        planners[goal, "astar_w1"] = AStarPathPlanner(START, goal, map_path, weight=1.0, **files)
        planners[goal, "astar_w5"] = AStarPathPlanner(START, goal, map_path, weight=SIMULATION_WEIGHT, **files)
for key, planner in planners.items():
    RESULTS[key] = (len(set(planner.explored_nodes)), length_m(planner.path))

grid = planners[GOAL_BEHIND, "dijkstra"].grid
image = np.ones(grid.shape + (3,))
image[grid == 0.75] = 0.82                      # clearance
image[grid == 1.0] = to_rgb(style.OBSTACLE)

fig = plt.figure(figsize=(6.4, 5.2))
ax = fig.add_subplot()
ax.imshow(image, origin="lower", interpolation="nearest",
          extent=(X_LIM.min_value(), X_LIM.max_value(), Y_LIM.min_value(), Y_LIM.max_value()))
for name, color, line, label in (("astar_w5", style.ERROR, "-", "A* of the repository, $w = 5$"),
                                 ("astar_w1", style.ESTIMATE, "-", "A* of the repository, $w = 1$"),
                                 ("dijkstra", style.VEHICLE, "--", "shortest path (Dijkstra)")):
    path = centers_m(planners[GOAL_BEHIND, name].path)
    ax.plot(path[:, 0], path[:, 1], line, color=color,
            label=f"{label}: {RESULTS[GOAL_BEHIND, name][1]:.1f} m")
start, goal = centers_m(planners[GOAL_BEHIND, "dijkstra"].path)[[0, -1]]
ax.plot(*start, "o", color=style.VEHICLE, markersize=6)
ax.plot(*goal, "*", color=style.ERROR, markersize=13)
ax.set_xlim(-5, 30)
ax.set_ylim(-5, 26)
ax.set_aspect("equal")
ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=1, frameon=False, fontsize=10)

if __name__ == "__main__":
    for (goal, name), (cells, length) in RESULTS.items():
        print(f"goal {goal}, {name}: {cells} cells, {length:.2f} m")
