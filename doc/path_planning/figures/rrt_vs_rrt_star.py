"""
rrt_vs_rrt_star.py

Figure of the trees and the paths of RRT and RRT* for the same random samples,
and of the length of the path of RRT* against the number of iterations. Both
planners are imported from src/

Author: Shisato Yano
"""

import contextlib
import io
import math
import sys
import tempfile
from pathlib import Path

import numpy as np
import numpy.typing as npt
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap

import figure_style as style

COMPONENTS = Path(__file__).absolute().parents[3] / "src" / "components"
for folder in ("visualization", "plan/rrt", "plan/rrt_star"):
    sys.path.append(str(COMPONENTS / folder))
from min_max import MinMax
from rrt_path_planner import RrtPathPlanner
from rrt_star_path_planner import RrtStarPathPlanner

SIZE_M = 10.0       # side of the square map [m]
RESOLUTION_M = 0.25  # size of a cell [m]
WALL_X_M = (4.75, 5.25)  # left and right side of the wall [m]
GAP_Y_M = (7.0, 8.0)     # lower and upper side of the gap in the wall [m]
START, GOAL = (2.0, 3.0), (8.0, 3.0)  # [m]
STEP_M = 0.5        # step size d_step [m]
ITERATIONS = 600
SEEDS = range(5)    # the trees are drawn for the first one


class CountingRrt(RrtPathPlanner):
    """The RRT planner of the repository, which also counts its iterations"""

    num_iterations = 0

    def get_nearest_node(self, nodes: list[tuple[float, float]],
                         random_point: tuple[float, float]) -> tuple[float, float]:
        # The search calls this once per iteration
        self.num_iterations += 1
        return super().get_nearest_node(nodes, random_point)


def wall_map() -> npt.NDArray[np.float64]:
    """Return the occupancy grid (rows x columns) of a wall with a gap, 0 is a free cell"""

    cells = round(SIZE_M / RESOLUTION_M)
    grid = np.zeros((cells, cells))
    left, right, lower, upper = (round(side / RESOLUTION_M) for side in WALL_X_M + GAP_Y_M)
    grid[:, left:right] = 1
    grid[lower:upper, left:right] = 0
    return grid


def length_m(path: list[tuple[float, float]]) -> float:
    """Return the length of a path [m]"""

    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


# The shortest path bends at the two lower corners of the gap
SHORTEST_M = length_m([START, (WALL_X_M[0], GAP_Y_M[0]), (WALL_X_M[1], GAP_Y_M[0]), GOAL])

rrt, rrt_star = {}, {}
# The planners write their path files, so they go to a temporary folder
with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
    np.save(folder + "/map.npy", wall_map())
    for seed in SEEDS:
        for planner_class, planners in ((CountingRrt, rrt), (RrtStarPathPlanner, rrt_star)):
            np.random.seed(seed)
            planners[seed] = planner_class(START, GOAL, folder + "/map.npy", x_lim=MinMax(0, SIZE_M),
                                           y_lim=MinMax(0, SIZE_M), path_filename=folder + "/path.json",
                                           max_iterations=ITERATIONS, step_size=STEP_M)
            assert planners[seed].path[-1] == GOAL, "the figure needs seeds that reach the goal"

fig = plt.figure(figsize=(8.0, 7.6))
layout = fig.add_gridspec(2, 2, height_ratios=(1.35, 1.0))
first = SEEDS[0]
for column, (name, planner) in enumerate(((f"RRT, stops after {rrt[first].num_iterations} iterations", rrt[first]),
                                          (f"RRT*, after {ITERATIONS} iterations", rrt_star[first]))):
    ax = fig.add_subplot(layout[0, column])
    ax.imshow(planner.grid, origin="lower", interpolation="nearest", extent=(0, SIZE_M, 0, SIZE_M),
              cmap=ListedColormap(["white", style.OBSTACLE]))
    ax.add_collection(LineCollection(planner.tree_edges, colors=style.COURSE, linewidths=0.7))
    ax.plot(*zip(*planner.path), color=style.VEHICLE, linewidth=2.6)
    ax.plot(*START, "o", color=style.VEHICLE, markersize=7)
    ax.plot(*GOAL, "*", color=style.ERROR, markersize=14, zorder=3)
    ax.set_title(f"{name}:\n{length_m(planner.path):.2f} m")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]" if column == 0 else "")

ax = fig.add_subplot(layout[1, :])
for seed in SEEDS:
    iterations, lengths, _ = zip(*rrt_star[seed].path_history)
    strong = seed == first
    ax.step(iterations + (ITERATIONS,), lengths + (lengths[-1],), where="post", color=style.VEHICLE,
            alpha=1.0 if strong else 0.35, linewidth=2.4 if strong else 1.4, zorder=3 if strong else 2,
            label=f"RRT*, seed {first}" if strong else ("RRT*, other seeds" if seed == SEEDS[1] else None))
    ax.plot(rrt[seed].num_iterations, length_m(rrt[seed].path), "s", color=style.ESTIMATE, markersize=8 if strong else 6,
            alpha=1.0 if strong else 0.5, label="RRT, stops here" if strong else None)
ax.axhline(SHORTEST_M, color=style.COURSE, linestyle="--", linewidth=1.4, label=f"shortest path, {SHORTEST_M:.2f} m")
ax.set_xlim(0, ITERATIONS)
ax.set_xlabel("iteration")
ax.set_ylabel("path length [m]")
ax.legend(loc="upper right", fontsize=10, frameon=False)
fig.tight_layout()

if __name__ == "__main__":
    print(f"shortest path: {SHORTEST_M:.3f} m")
    for seed in SEEDS:
        history = rrt_star[seed].path_history
        print(f"seed {seed}: RRT {length_m(rrt[seed].path):.2f} m after {rrt[seed].num_iterations} iterations, "
              f"RRT* first {history[0][1]:.2f} m, after {ITERATIONS} iterations {length_m(rrt_star[seed].path):.2f} m, "
              f"same first connection: {abs(history[0][0] - rrt[seed].num_iterations) <= 1}")
