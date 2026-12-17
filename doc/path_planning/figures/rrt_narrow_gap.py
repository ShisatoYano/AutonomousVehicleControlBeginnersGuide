"""
rrt_narrow_gap.py

Figure of the number of iterations that RRT needs to reach the goal behind a
wall, against the width of the gap in the wall. The planner is imported from
src/ and run with several seeds for each width

Author: Shisato Yano
"""

import contextlib
import io
import sys
import tempfile
from pathlib import Path

import numpy as np
import numpy.typing as npt
import matplotlib.pyplot as plt

import figure_style as style

COMPONENTS = Path(__file__).absolute().parents[3] / "src" / "components"
for folder in ("visualization", "plan/rrt"):
    sys.path.append(str(COMPONENTS / folder))
from min_max import MinMax
from rrt_path_planner import RrtPathPlanner

# The map of rrt_vs_rrt_star.py, with gaps of different widths around the same height
SIZE_M = 10.0       # side of the square map [m]
RESOLUTION_M = 0.125  # size of a cell [m], small enough to center every gap at the same height
WALL_X_M = (4.75, 5.25)  # left and right side of the wall [m]
GAP_CENTER_M = 7.5       # height of the middle of the gap in the wall [m]
GAP_WIDTHS_M = (2.0, 1.0, 0.5, 0.25)
START, GOAL = (2.0, 3.0), (8.0, 3.0)  # [m]
STEP_M = 0.5        # step size d_step [m]
MAX_ITERATIONS = 500
SEEDS = range(21)  # an odd number, so the median is one of the runs


class CountingRrt(RrtPathPlanner):
    """The RRT planner of the repository, which also counts its iterations"""

    num_iterations = 0

    def get_nearest_node(self, nodes: list[tuple[float, float]],
                         random_point: tuple[float, float]) -> tuple[float, float]:
        # The search calls this once per iteration
        self.num_iterations += 1
        return super().get_nearest_node(nodes, random_point)


def wall_map(gap_m: float) -> npt.NDArray[np.float64]:
    """Return the occupancy grid (rows x columns) of a wall with a gap of a width [m], 0 is a free cell"""

    cells = round(SIZE_M / RESOLUTION_M)
    grid = np.zeros((cells, cells))
    left, right, lower, upper = (round(side / RESOLUTION_M)
                                 for side in WALL_X_M + (GAP_CENTER_M - gap_m / 2, GAP_CENTER_M + gap_m / 2))
    grid[:, left:right] = 1
    grid[lower:upper, left:right] = 0
    return grid


# Iterations until the goal was reached, infinity for a run that didn't reach it: width [m] -> one value per seed
ITERATIONS = {}
# The planner writes its path file, so it goes to a temporary folder
with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
    for width in GAP_WIDTHS_M:
        np.save(folder + "/map.npy", wall_map(width))
        counts = []
        for seed in SEEDS:
            np.random.seed(seed)
            planner = CountingRrt(START, GOAL, folder + "/map.npy", x_lim=MinMax(0, SIZE_M), y_lim=MinMax(0, SIZE_M),
                                  path_filename=folder + "/path.json", max_iterations=MAX_ITERATIONS, step_size=STEP_M)
            counts.append(planner.num_iterations if planner.path[-1] == GOAL else np.inf)
        ITERATIONS[width] = np.array(counts)

# A run that didn't reach the goal counts as longer than all the others, so the median is infinity,
# which means above MAX_ITERATIONS, when more than half of the runs didn't reach it
MEDIANS = {width: np.median(counts) for width, counts in ITERATIONS.items()}

FAILED_Y = MAX_ITERATIONS + 45  # height of the runs that didn't reach the goal
fig, ax = plt.subplots(figsize=(7.4, 4.6))
for position, width in enumerate(GAP_WIDTHS_M):
    counts = ITERATIONS[width]
    reached = np.isfinite(counts)
    spread = np.linspace(-0.22, 0.22, len(SEEDS))
    ax.plot(position + spread[reached], counts[reached], "o", color=style.VEHICLE, markersize=4.5, alpha=0.55,
            label="one run" if position == 0 else None)
    ax.plot(position + spread[~reached], np.full((~reached).sum(), FAILED_Y), "x", color=style.ERROR, markersize=6,
            label=f"not reached in {MAX_ITERATIONS} iterations" if position == len(GAP_WIDTHS_M) - 1 else None)
    if np.isfinite(MEDIANS[width]):
        ax.plot([position - 0.32, position + 0.32], [MEDIANS[width]] * 2, color=style.OBSTACLE, linewidth=2.4,
                label="median of all runs" if position == 0 else None)
    else:
        ax.annotate(f"median above {MAX_ITERATIONS}", (position, 350), ha="center", va="center", fontsize=10)
    ax.annotate(f"{reached.sum()}/{len(SEEDS)}", (position, FAILED_Y + 55), ha="center", va="center", fontsize=11)
ax.annotate("reached:", (-0.45, FAILED_Y + 55), ha="right", va="center", fontsize=11, annotation_clip=False)
ax.axhline(MAX_ITERATIONS, color=style.COURSE, linestyle="--", linewidth=1.2)
ax.set_xticks(range(len(GAP_WIDTHS_M)), [f"{width:g}" for width in GAP_WIDTHS_M])
ax.set_yticks(range(0, MAX_ITERATIONS + 1, 100))
ax.set_xlim(-0.45, len(GAP_WIDTHS_M) - 0.55)
ax.set_ylim(0, FAILED_Y + 95)
ax.set_xlabel("width of the gap [m]")
ax.set_ylabel("iterations to reach the goal")
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3, fontsize=10, frameon=False)
fig.tight_layout()

if __name__ == "__main__":
    for width, counts in ITERATIONS.items():
        reached = counts[np.isfinite(counts)]
        print(f"gap {width} m: reached {len(reached)}/{len(SEEDS)}, median of all runs {MEDIANS[width]:.1f}, "
              f"shortest {reached.min():.0f}, longest that reached {reached.max():.0f}")
