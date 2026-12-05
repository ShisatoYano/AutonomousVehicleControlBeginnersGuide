# 8.1 Graph search on a grid: Dijkstra and A*

Path planning algorithms for autonomous vehicles start with graph search: Dijkstra's algorithm and A* explained, with their equations and a Python simulation on an occupancy grid. Both find a path from a start to a goal on a grid map by expanding cells in order of cost, and A* adds an estimate of the remaining cost to expand far fewer of them. After this section, you can say when the path they return is the shortest one, choose a heuristic for a grid with diagonal moves, and explain what a weight on the heuristic trades.

## Problem and intuition

The map of [Chapter 7](../mapping/index.md) is an occupancy grid: the plane is cut into square cells, and each cell is either free or occupied. The obstacles are grown by a clearance before they are marked, so a vehicle whose center stays in free cells keeps its body away from them. Planning a route on this map means finding a chain of free cells from the cell of the start to the cell of the goal, as short as possible.

A grid is a graph. Each free cell is a node, and it is connected to its free neighbors: the four cells that share a side with it and the four that share a corner, eight in all. Moving to a neighbor has a cost, the distance between the two cell centers. A path is a sequence of such moves, and its cost is the sum of their costs.

Dijkstra's algorithm [1] finds the cheapest path by expanding nodes in order of their cost from the start: first the start, then its neighbors, then the nodes a little farther, like a wave that spreads in every direction until it reaches the goal. It never looks at where the goal is, so most of the work goes into directions that lead away from it.

A* [2] uses the same wave but aims it. For every node it adds two numbers: the cost already paid from the start, and an estimate of the cost still to pay to the goal, the **heuristic**. Nodes with a small sum are expanded first, so the search runs toward the goal and spreads sideways only where an obstacle is in the way. If the estimate never exceeds the real remaining cost, the path is still the cheapest one.

```{figure} figures/graph_search_expanded.svg
:alt: Two copies of a map with two rectangular obstacles, a start on the left and a goal on the lower right behind the second obstacle. On the left, the cells expanded by Dijkstra's algorithm cover almost the whole map. On the right, the cells expanded by A* cover only a band between the start and the goal, below the first obstacle. Both paths pass under the second obstacle.

The cells expanded (orange) on the map of the A* simulation, with cells of 0.5 m, and the path found (blue) from the start (dot) to the goal (star). Obstacles are dark, their clearance is gray. Dijkstra's algorithm expands 7140 of the 8408 free cells, A* 1875. The two paths are different, but both are 55.80 m long: a grid often has several shortest paths. Dijkstra's algorithm is the planner of the repository. A* is computed by the figure script with the equations of this section; the A* planner of the repository simplifies them, see [Limits](#limits).
```

**Run it** from the repository root: `python src/simulations/path_planning/astar_path_planning/astar_path_planning.py` ([code on GitHub](/src/simulations/path_planning/astar_path_planning)). Dijkstra's algorithm is `python src/simulations/path_planning/dijkstra_path_planning/dijkstra_path_planning.py` ([code on GitHub](/src/simulations/path_planning/dijkstra_path_planning)).

## Theory

### Costs on the grid

Let $n$ be a node, a free cell of the grid, and $n'$ one of its neighbors. The cost of the move is the distance between the two cell centers, counted in cells:

\begin{equation*}
c(n, n') =
\begin{cases}
1 & \text{for a move along a side} \\
\sqrt{2} & \text{for a diagonal move}
\end{cases}
\tag{1}
\end{equation*}

Multiplied by the cell size, 0.5 m on the map above, it is a distance in meters. The cost of a path is the sum of the costs of its moves.

Three numbers are attached to a node during the search:

- $g(n)$: the cost of the cheapest path found so far from the start to $n$,
- $h(n)$: the heuristic, an estimate of the cost of the cheapest path from $n$ to the goal, computed without searching,
- $f(n)$: their sum, an estimate of the cost of the cheapest path from the start to the goal that goes through $n$:

$$
f(n) = g(n) + h(n) \tag{2}
$$

These symbols are the ones of the search literature [2]. The heuristic $h(n)$ is not the observation model $h(\mathbf{x})$ of [Chapter 6](../localization/index.md).

The search keeps the nodes it has reached but not yet expanded in a list called **open**, and always expands the open node with the smallest $f$. Expanding a node means looking at each neighbor $n'$ and computing the cost of reaching it through $n$, $g(n) + c(n, n')$. If that is lower than the $g(n')$ known so far, the neighbor gets the new cost and remembers $n$ as the node it was reached from.

### Dijkstra's algorithm: h = 0

With $h(n) = 0$ for every node, (2) becomes $f(n) = g(n)$: the open node with the lowest cost from the start is expanded first. This is Dijkstra's algorithm [1]. Since every move has a positive cost, a node reached later can't offer a cheaper way to a node expanded earlier. So when a node is expanded, its $g$ is already the cost of the cheapest path to it, and when the goal is expanded, the search can stop: its path is the shortest one.

The price is the number of expanded nodes. All nodes cheaper than the goal are expanded first, in every direction.

### A*: when is the path the shortest?

Let $h^*(n)$ be the true cost of the cheapest path from $n$ to the goal, which the search doesn't know. A heuristic is **admissible** if it never overestimates:

$$
h(n) \le h^*(n) \quad \text{for every node } n \tag{3}
$$

With an admissible heuristic, the path that A* returns is a shortest one [2]. The reason: as long as the goal has not been expanded, some node $n$ of a shortest path is open with its final $g$, and its $f(n) = g(n) + h(n)$ is at most the cost of that shortest path, because $h$ doesn't overestimate the rest. The goal itself has $h = 0$, so its $f$ is the cost of the path found to it. A* expands the smallest $f$ first, so it can't expand the goal with a cost above the cost of the shortest path.

A heuristic is **consistent** if it never drops by more than the cost of the move:

$$
h(n) \le c(n, n') + h(n') \quad \text{for every move, and } h = 0 \text{ at the goal} \tag{4}
$$

A consistent heuristic is also admissible, and it gives A* the property that makes Dijkstra's algorithm simple: $f$ never decreases along a path, so a node has its final $g$ when it is expanded, and no node needs to be expanded twice [2, 4]. $h = 0$ is consistent, so Dijkstra's algorithm is A* with the weakest consistent heuristic.

Between two admissible heuristics, the larger one is better. A* must expand every node whose $f$ is below the cost of the shortest path, and a larger $h$ leaves fewer of them. In the figure above, the heuristic of the next section takes the expanded cells from 7140 down to 1875.

### A heuristic for eight neighbors: the octile distance

The best admissible heuristic that needs no search is the cost of the cheapest path on an empty grid. Let $\Delta x$ and $\Delta y$ be the distances from $n$ to the goal in columns and rows, without sign. With the costs (1), the cheapest path makes as many diagonal moves as possible, $\min(\Delta x, \Delta y)$ of them, and covers what is left with $\max(\Delta x, \Delta y) - \min(\Delta x, \Delta y)$ moves along a side:

$$
h(n) = \max(\Delta x, \Delta y) + (\sqrt{2} - 1)\,\min(\Delta x, \Delta y) \tag{5}
$$

This is the **octile distance**. Obstacles can only make the real path longer, so (5) is admissible, and it is also consistent.

Other distances are tempting, and each fits a different grid:

| Heuristic | $h(n)$ | With the costs (1) |
|---|---|---|
| Manhattan | $\Delta x + \Delta y$ | Not admissible: it counts a diagonal move, which costs $\sqrt{2}$, as 2. It is the right choice when only the four moves along a side are allowed |
| Chebyshev | $\max(\Delta x, \Delta y)$ | Admissible, but lower than (5), so more nodes are expanded. It is exact when a diagonal move costs 1 |
| Euclidean | $\sqrt{\Delta x^2 + \Delta y^2}$ | Admissible, but lower than (5): the grid can't move in a straight line at every angle |
| Octile | (5) | Admissible, and exact on an empty grid |

### Weighted A*: trading length for speed

Even with a good heuristic, A* expands every node that could still be on a shortest path. When a slightly longer path is acceptable, the heuristic can be given more weight than the cost already paid [3]:

$$
f(n) = g(n) + w\,h(n), \quad w \ge 1 \tag{6}
$$

With $w = 1$ this is A*, and $w = 0$ would be Dijkstra's algorithm. With $w > 1$ the search prefers nodes that look close to the goal, even if reaching them was expensive, and it commits to one way around an obstacle instead of exploring both. The weighted heuristic $w\,h$ may overestimate, so the path is not always a shortest one. But the loss has a limit: if $h$ is consistent, the cost $C$ of the path found is at most $w$ times the cost $C^*$ of a shortest path,

$$
C \le w\,C^* \tag{7}
$$

and this holds even when every node is expanded only once [4].

On the map of the figure, with the octile distance:

| $w$ | Expanded cells | Path length |
|---|---|---|
| 1 | 1875 | 55.80 m |
| 1.5 | 125 | 55.80 m |
| 2 | 113 | 55.80 m |
| 3 | 108 | 56.09 m |
| 5 | 108 | 56.09 m |

A small weight already removes most of the work, and the path gets 0.5 % longer only from $w = 3$ on, far inside the limit (7). This is one map, not a rule: the gain and the loss depend on the obstacles. In a dead end that points toward the goal, a large weight makes the search fill the dead end before it turns around.

## Algorithm

```text
Input: the grid, the start cell, the goal cell, the weight w (1 for A*)

1. Put the start in open with g = 0 and f = w h(start)                (6)
2. Take the node n with the smallest f out of open.
   If open is empty, there is no path: stop
3. If n was expanded before, go back to 2
4. If n is the goal, go to 6
5. Expand n. For each of its 8 neighbors n' that is a free cell:
     g_new = g(n) + c(n, n')                                           (1)
     if n' has no g yet, or g_new < g(n'):
       g(n') = g_new
       came_from(n') = n
       put n' in open with f = g_new + w h(n')                         (6)
   Go back to 2
6. Follow came_from from the goal back to the start,
   and reverse the list: this is the path

Dijkstra's algorithm is the same with h = 0.
```

Open is a priority queue (a binary heap), which gives the node with the smallest $f$ without sorting the whole list. A node whose $g$ is lowered is simply put in again, and its older entry is skipped in step 3 when it comes out.

## Limits

**Of graph search on a grid**

- **The path follows the grid.** It only turns in steps of 45°, and its corners are sharp. A vehicle can't follow it as it is: the simulations fit a cubic spline ([4.1](../path_tracking/cubic_spline.md)) through some of its points.
- **The vehicle is a point.** Nothing in the search knows the heading of the vehicle or how tightly it can turn, so a path can ask for a turn on the spot. The clearance around the obstacles covers the size of the body, not its motion. Searching over poses instead of cells is the topic of 8.2, Hybrid A*.
- **Resolution.** Smaller cells follow the obstacles more closely, but the number of cells grows with the square of the map's side. The clearance also closes a narrow gap between two obstacles, even one the vehicle could pass.
- **Diagonal moves and corners.** A diagonal move is allowed whenever the neighbor is free, also between two occupied cells that touch at a corner. The clearance usually keeps this from mattering.
- **A fixed map.** When the map changes, the search starts again from nothing. Replanning is the topic of 8.3.

**What the code of the repository simplifies**

The two planners of the repository are not the same algorithm with and without a heuristic. They differ in the cost of a move:

| | Cost of a diagonal move | Heuristic | Is the path a shortest one? |
|---|---|---|---|
| `DijkstraPathPlanner` | $\sqrt{2}$, as in (1) | none | Yes |
| `AStarPathPlanner` | 1, the same as a move along a side | Manhattan distance, times $w$ | Not guaranteed |

- `AStarPathPlanner` counts moves, not distance. A path with the fewest moves is not always the shortest in meters, because a diagonal move covers $\sqrt{2}$ cells for the price of one.
- Its heuristic is the Manhattan distance. With a cost of 1 for every move, the cost of the cheapest path on an empty grid is the Chebyshev distance, so the Manhattan distance overestimates, by a factor of 2 on a pure diagonal. It is not admissible (3), even with $w = 1$, and the guarantee of a shortest path is lost. The docstrings of `heuristic()` and `search()` in [`astar_path_planner.py`](/src/components/plan/astar/astar_path_planner.py) say so.
- The simulation `astar_path_planning.py` runs it with $w = 5$.
- It has no step 3: a node that is put in open again is expanded again.

What this costs depends on the goal. The table counts the expanded cells and measures every path with the costs (1), on the map of the simulation:

| Goal | Planner | Expanded cells | Path length |
|---|---|---|---|
| (50, -10) m, the goal of the simulation | `DijkstraPathPlanner` | 7140 | 55.80 m |
| | `AStarPathPlanner`, $w = 1$ | 537 | 55.80 m |
| | `AStarPathPlanner`, $w = 5$ | 113 | 55.80 m |
| (11.5, 24.5) m, behind the first obstacle | `DijkstraPathPlanner` | 5000 | 38.54 m |
| | `AStarPathPlanner`, $w = 1$ | 476 | 39.78 m |
| | `AStarPathPlanner`, $w = 5$ | 628 | 52.49 m |

For the goal of the simulation, the simplified planner happens to return a path as short as the shortest one, with very few expanded cells. For the goal behind the obstacle it doesn't: the path is 3 % longer with $w = 1$ and 36 % longer with $w = 5$, where its path goes around the obstacle on the longer side. There, $w = 5$ doesn't even save work: it expands more cells than $w = 1$.

```{figure} figures/graph_search_repository.svg
:alt: A map with one large rectangular obstacle. The start is below its lower left corner and the goal is above its upper edge, to the right of the middle. The shortest path goes around the left side of the obstacle. The path of the A* planner with weight 1 also goes around the left side, with a detour at the beginning. The path with weight 5 goes around the right side and is much longer.

Paths of the planners of the repository to a goal (star) behind the first obstacle, measured with the costs (1). `AStarPathPlanner` counts every move as 1 and uses the Manhattan distance, so its path is not always a shortest one; with the weight of the simulation, $w = 5$, it goes around the obstacle on the longer side.
```

[#102](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/102) chose to explain these simplifications in the docstrings rather than change the planner, so the simulation keeps its behavior.

## Check your understanding

1. The heuristic of a search returns twice the real remaining cost for some nodes. What can happen to the path that A* returns, and what stays true?

   <details><summary>Answer</summary>

   The heuristic is not admissible (3), so the argument for the shortest path breaks: a node of a shortest path can have an $f$ above the cost of that path, and the goal can be expanded first through a longer path. A* still returns a path if one exists. If the heuristic is a consistent one multiplied by 2, this is weighted A* (6) with $w = 2$, and (7) limits the cost to twice that of a shortest path.

   </details>

2. Why is Dijkstra's algorithm the same as A* with $h = 0$, and why does it expand more nodes than A* with the octile distance?

   <details><summary>Answer</summary>

   With $h = 0$, (2) gives $f(n) = g(n)$, so the open node with the lowest cost from the start is expanded first, which is the rule of Dijkstra's algorithm. A* expands the nodes whose $f$ is below the cost of the shortest path. With $h = 0$ these are all nodes closer to the start than the goal is, in every direction. The octile distance (5) raises $f$ for the nodes that lie away from the goal, so fewer of them are below that cost.

   </details>

3. A planner uses the eight neighbors but counts a diagonal move as 1 instead of $\sqrt{2}$. What does its "shortest" path minimize, and which heuristic is exact for it on an empty grid?

   <details><summary>Answer</summary>

   It minimizes the number of moves, not the distance: a staircase of diagonal moves and a straight line of the same number of moves look equally good, although the staircase is longer in meters by up to a factor of $\sqrt{2}$. On an empty grid the fewest moves to the goal are $\max(\Delta x, \Delta y)$, the Chebyshev distance. The Manhattan distance overestimates this cost, so it is not admissible for this planner, which is the case of `AStarPathPlanner` in [Limits](#limits).

   </details>

```{note}
This section has its theory. The code walkthrough, experiments and exercises are added after the code roadmap's Phase 1 ([#131](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131)), when the interfaces they show are stable.
```

## References

1. E. W. Dijkstra, "A note on two problems in connexion with graphs", Numerische Mathematik, vol. 1, pp. 269–271, 1959. [DOI](https://doi.org/10.1007/BF01386390)
2. P. E. Hart, N. J. Nilsson and B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths", IEEE Transactions on Systems Science and Cybernetics, vol. 4, no. 2, pp. 100–107, 1968. The paper that introduced A* and the conditions (3) and (4). [DOI](https://doi.org/10.1109/TSSC.1968.300136)
3. I. Pohl, "Heuristic search viewed as path finding in a graph", Artificial Intelligence, vol. 1, no. 3–4, pp. 193–204, 1970. Search with a weight between the cost paid and the heuristic. [DOI](https://doi.org/10.1016/0004-3702(70)90007-X)
4. M. Likhachev, G. Gordon and S. Thrun, "ARA*: Anytime A* with Provable Bounds on Sub-Optimality", Advances in Neural Information Processing Systems 16 (NIPS 2003). Section 2.1 gives A* with a weighted heuristic and the limit (7). [Paper](https://proceedings.neurips.cc/paper/2003/hash/ee8fe9093fbbb687bef15a38facc44d2-Abstract.html)
5. S. M. LaValle, "Planning Algorithms", Cambridge University Press, 2006. Section 2.2.2 of the online version covers Dijkstra's algorithm and A* as forward search methods. [Free online](https://lavalle.pl/planning/)
