"""
rrt_star_one_step.py

Figure of what RRT and RRT* do with the same new node: RRT connects it to the
nearest node, RRT* chooses the parent with the lowest cost and then rewires the
neighbors that are cheaper to reach through it. The costs and the choices are
computed with the equations of the section

Author: Shisato Yano
"""

import numpy as np
import matplotlib.pyplot as plt

import figure_style as style

STEP_M = 1.0             # step size d_step [m]
RADIUS_M = 2.0 * STEP_M  # neighborhood radius r_near [m], the default of the RRT* planner

# The tree before the step: name -> (position [m], parent)
TREE = {
    "start": ((0.0, 0.0), None),
    "a": ((0.1, 0.98), "start"),
    "b": ((0.75, 1.7), "a"),
    "nearest": ((1.6, 1.9), "b"),
    "c": ((0.95, -0.1), "start"),
    "d": ((1.7, 0.35), "c"),
    "e": ((0.75, 2.7), "b"),
    "f": ((1.55, 3.3), "e"),
    "g": ((2.5, 3.0), "f"),
    "h": ((3.2, 3.69), "g"),
}
SAMPLE = np.array([3.0, 1.5])  # sampled point p_rand [m]

points = {name: np.array(position) for name, (position, _) in TREE.items()}
parents = {name: parent for name, (_, parent) in TREE.items()}


def distance_m(name_1: str, name_2: str) -> float:
    """Return the distance between two nodes [m], equation (1) of the section"""

    return float(np.linalg.norm(points[name_1] - points[name_2]))


def tree_cost_m(tree: dict[str, str | None], name: str) -> float:
    """Return the cost g of a node [m]: the length of the branch from the start to it"""

    parent = tree[name]
    return 0.0 if parent is None else tree_cost_m(tree, parent) + distance_m(parent, name)


# Nearest node, and one step toward the sample (2)
nearest = min(points, key=lambda name: np.linalg.norm(points[name] - SAMPLE))
gap = SAMPLE - points[nearest]
points["new"] = points[nearest] + min(STEP_M, np.linalg.norm(gap)) * gap / np.linalg.norm(gap)
neighbors = [name for name in TREE if distance_m(name, "new") <= RADIUS_M]

# RRT: the parent is the nearest node (3)
rrt = {**parents, "new": nearest}
# RRT*, choose parent: the neighbor that gives the lowest cost (4)
chosen = {**parents, "new": min(neighbors, key=lambda name: tree_cost_m(parents, name) + distance_m(name, "new"))}
# RRT*, rewire: the neighbors that are cheaper to reach through the new node (5)
rewired = dict(chosen)
for name in neighbors:
    if tree_cost_m(rewired, "new") + distance_m("new", name) < tree_cost_m(rewired, name):
        rewired[name] = "new"


def draw(ax: plt.Axes, before: dict[str, str | None], after: dict[str, str | None],
         costs: dict[str, tuple[float, float]], title: str) -> None:
    """
    Draw the tree after a step, with the edges that the step added and removed
    before, after: parent of each node before and after the step
    costs: nodes whose cost g is written, with the offset of the text [m].
        A cost that the step lowered is written with its old value
    """

    for name, parent in after.items():
        if parent is None:
            continue
        new = before.get(name) != parent
        ax.plot(*zip(points[parent], points[name]), color=style.VEHICLE if new else style.COURSE,
                linewidth=2.6 if new else 1.4, zorder=2 if new else 1)
        if new and name in before:
            ax.plot(*zip(points[before[name]], points[name]), ":", color=style.ERROR, linewidth=2.0)
    for name in after:
        ax.plot(*points[name], "o", color=style.VEHICLE if name in ("new", "start") else style.COURSE,
                markersize=8 if name == "new" else 6, zorder=3)
    for name, offset in costs.items():
        text = f"{tree_cost_m(after, name):.2f}"
        if name in before and tree_cost_m(after, name) < tree_cost_m(before, name):
            text = rf"{tree_cost_m(before, name):.2f} $\to$ " + text
        ax.annotate(text, points[name] + np.array(offset), fontsize=10,
                    ha="center", va="center")
    ax.annotate("start", points["start"] + np.array([0.0, -0.27]), fontsize=10, ha="center", va="center")
    ax.set_title(title)
    ax.set_xlim(-0.45, 4.75)
    ax.set_ylim(-0.6, 4.1)
    ax.set_aspect("equal")
    ax.axis("off")


fig, axes = plt.subplots(1, 3, figsize=(10.2, 3.6))
draw(axes[0], parents, rrt, {"nearest": (-0.3, -0.33), "new": (0.24, -0.4)}, "RRT: connect to the nearest")
axes[0].plot(*zip(points["new"], SAMPLE), "--", color=style.MEASUREMENT, linewidth=1.2)
axes[0].plot(*SAMPLE, "x", color=style.MEASUREMENT, markersize=8, markeredgewidth=2)
axes[0].annotate(r"$\mathbf{p}_\mathrm{rand}$", SAMPLE + np.array([0.15, 0.0]), va="center", color=style.MEASUREMENT)
axes[0].annotate(r"$\mathbf{p}_\mathrm{nearest}$", points["nearest"] + np.array([-0.1, 0.3]), ha="center", va="center")
axes[0].annotate(r"$\mathbf{p}_\mathrm{new}$", points["new"] + np.array([0.1, 0.33]), ha="center", va="center",
                 color=style.VEHICLE)
axes[0].annotate(r"$d_\mathrm{step}$", (points["nearest"] + points["new"]) / 2 + np.array([-0.02, -0.25]),
                 ha="center", va="center", color=style.VEHICLE)

draw(axes[1], parents, chosen, {"nearest": (-0.1, 0.27), "d": (0.42, -0.12), "new": (0.46, 0.0)},
     "RRT*: 1. choose parent")
draw(axes[2], chosen, rewired, {"new": (0.46, 0.0), "g": (-0.82, -0.42), "h": (0.8, 0.22)}, "RRT*: 2. rewire")
for ax in axes[1:]:
    ax.add_patch(plt.Circle(points["new"], RADIUS_M, fill=False, linestyle="--", color=style.ESTIMATE, linewidth=1.3))
axes[1].annotate(r"$r_\mathrm{near}$", points["new"] + RADIUS_M * np.array([0.72, -0.72]) + np.array([0.12, -0.1]),
                 ha="left", va="center", color=style.ESTIMATE)
fig.tight_layout()

if __name__ == "__main__":
    print(f"nearest: {nearest}, neighbors: {neighbors}")
    for title, tree in (("before", parents), ("RRT", rrt), ("choose parent", chosen), ("rewire", rewired)):
        print(title, {name: (parent, round(tree_cost_m(tree, name), 2)) for name, parent in tree.items()})
