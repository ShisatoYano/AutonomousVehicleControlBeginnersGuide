# 8.3 Replanning: D*

D* (Dynamic A*) path planning explained, with its equations and a Python simulation: how a backward search repairs a grid path after a new obstacle appears. After this section, you can follow a cost increase through LOWER and RAISE states, explain the key order used by the original D* repair, and say why this implementation does more work in the simulation than a new search.

## Problem and intuition

A vehicle can plan through every obstacle on its map and still meet an obstacle that was not on the map. It could throw away the first search and plan again from its current cell. That repeats work wherever the map did not change.

D* [1] is meant to reuse that work. It searches backward, from the goal toward the vehicle, and stores two things at every cell it reaches: the known cost from that cell to the goal, and a parent pointer to the next cell toward the goal. When a new obstacle breaks some of those pointers, D* puts the affected cells back on OPEN and spreads the higher costs through the old search result. Cells whose best route is unchanged can keep their costs and parents.

![The D* search spreading backward from the goal, finding the first path, and processing the changed map after a new obstacle blocks that path](/src/simulations/path_planning/dstar_path_planning/dstar_search.gif)

*The grid search of the D* simulation. The first search runs from the goal to the start. A new rectangular obstacle then blocks the path, and D* repairs the costs and parent pointers before extracting another path.*

![A vehicle following the first course, detecting a new obstacle, and switching to the replanned course](/src/simulations/path_planning/dstar_path_planning/dstar_navigate.gif)

*The navigation part of the simulation. The grid paths are fitted with cubic splines and followed with Pure Pursuit. The spline and controller show how the result can be used; they are not parts of D*.*

**Run it** from the repository root: `python src/simulations/path_planning/dstar_path_planning/dstar_path_planning.py` ([code on GitHub](/src/simulations/path_planning/dstar_path_planning)).

## Theory

### Costs and parents point to the goal

As in [8.1](graph_search.md), let $n$ be a free cell and $n'$ one of its eight neighbors. The code uses 1.414 as the diagonal approximation to $\sqrt{2}$. It also checks both ends of a move, so the move cost is

\begin{equation*}
c(n,n') =
\begin{cases}
\infty & \text{if } n \text{ or } n' \text{ is occupied} \\
1 & \text{for a move along a side} \\
1.414 & \text{for a diagonal move.}
\end{cases}
\tag{1}
\end{equation*}

All costs in this section are in cells. Let $q(n)$ be D*'s current cost from $n$ to the goal. This is stored as `h` in the code; the section uses $q$ so it is not confused with the heuristic $h(n)$ of 8.1. The goal starts with $q=0$, and a cell whose best next cell is $n'$ has

$$
q(n) = c(n,n') + q(n'). \tag{2}
$$

Its parent points to $n'$. Following parents therefore goes from the vehicle to the goal, although the search that created them ran in the other direction.

### NEW, OPEN, CLOSED and the key

Every cell has one of three tags:

- **NEW**: D* has not processed the cell or put it on OPEN.
- **OPEN**: the cell is waiting to be processed.
- **CLOSED**: the cell has been processed, but a map change can open it again.

Besides $q(n)$, an OPEN cell stores a key $k(n)$, in cells. Suppose `_insert()` is called with a new cost $q_\mathrm{new}(n)$. The code chooses the new key from the cell's tag:

\begin{equation*}
k(n) \leftarrow
\begin{cases}
q_\mathrm{new}(n) & \text{if } n \text{ is NEW} \\
\min\!\left(k(n),q_\mathrm{new}(n)\right) & \text{if } n \text{ is OPEN} \\
\min\!\left(q(n),q_\mathrm{new}(n)\right) & \text{if } n \text{ is CLOSED.}
\end{cases}
\tag{3}
\end{equation*}

It then sets $q(n) \leftarrow q_\mathrm{new}(n)$, tags the cell OPEN and adds an entry to the priority queue. Thus $k$ remembers the smallest cost associated with the cell since it was put on OPEN: an OPEN cell keeps its smaller key, and a CLOSED cell that is opened again compares its old cost with its new one. `_process_state()` checks only whether the popped entry's cell is currently tagged OPEN; it does not check whether the entry holds the cell's current priority. A cell that was CLOSED and then opened again can therefore be popped through an older, lower-priority entry before the cell with the smallest current $k$. In the measured replanning run below, this happens on 56 pops, with the popped $k$ as much as 11.59 cells above the smallest $k$ then on OPEN; the returned path still costs 88.69 cells.

### LOWER and RAISE states

When `_process_state()` removes a cell $n$ from OPEN, it saves the key as $k_\mathrm{old}$ and compares it with the current cost $q(n)$.

A **LOWER** state has $k_\mathrm{old}=q(n)$. Its cost is the low value represented by its key. For each neighbor $n'$, the code offers the route through $n$ with cost $q(n)+c(n,n')$. It inserts $n'$ and makes $n$ its parent when $n'$ is NEW, when its existing parent is $n$ but its cost no longer matches that route, or when this route improves a cell with another parent. This is the wave that builds the first cost-to-goal map and spreads a decrease.

A **RAISE** state has $k_\mathrm{old}<q(n)$. Its cost has risen since the key was saved. This happens when an occupied cell that already had a finite cost is inserted with $q_\mathrm{new}=\infty$: (3) preserves its old finite cost as $k$, but changes $q$ to infinity. `update_obstacles()` also inserts every neighbor whose parent points through that cell with an infinite cost, so the broken branch begins to rise.

The RAISE case first asks whether a neighbor whose cost is no greater than $k_\mathrm{old}$ offers a cheaper route for $n$. If one does, $n$ changes its parent and lowers its cost. If that makes $q(n)=k_\mathrm{old}$, the same call continues as the LOWER case and spreads the corrected value.

If $n$ is still RAISE, the code continues repairing its neighborhood. A NEW neighbor, or a neighbor whose parent is $n$ and whose cost no longer agrees with (2), is pointed through $n$ and inserted with the corresponding cost, which can be infinity. If $n$ can improve a neighbor that does not point to it, $n$ is inserted again with its current cost so that it later leaves OPEN as LOWER. Finally, a CLOSED neighbor that may improve $n$ is opened again when its cost is above $k_\mathrm{old}$. Together these cases remove parent chains that used the new obstacle and look for an unaffected route back to the goal.

### Why OPEN has two orders

During the first search, all processed states are LOWER. The queue priority is

$$
k(n) + h_v(n), \tag{4}
$$

where $h_v(n)$ is the Euclidean distance from $n$ to the vehicle's cell, multiplied by `heuristic_weight` (1 by default), in cells. The search runs backward from the goal, so this **focused D*** order aims the wave at the vehicle. The search stops when the start is CLOSED instead of filling the map.

The original D* repair [1] mixes RAISE and LOWER states. Its tests compare neighboring costs with $k_\mathrm{old}$, so it requires states to leave OPEN in increasing $k$ order for those thresholds to mean that all smaller keys have been handled. Before repair, `replan()` attempts to give this implementation that order by rebuilding the queue with the pair

$$
\bigl(k(n), h_v(n)\bigr), \tag{5}
$$

so $k$ decides the order and distance to the vehicle only breaks a tie between equal keys. Using (4) for the original D* repair can take a state with a larger $k$ before a state with a smaller $k$ and break its RAISE/LOWER propagation; [#517](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/517) records the correction to the intended order. As the stale-entry behavior above shows, this implementation does not always achieve strict $k$ order. Strict $k$ order is not a rule for every D* variant: Focussed D* [2] uses a heuristic to focus repairs as well as the first search.

## Algorithm

```text
First search(grid, start, goal)
1. Set every cell to NEW, with q = infinity and k = infinity.
2. Insert the goal with q_new = 0, set its parent to none.                 (3)
3. Until the start is CLOSED:
     a. Remove the valid OPEN cell with the smallest k + h_v.             (4)
        If OPEN is empty, stop: there is no path.
     b. Mark it CLOSED and process it as LOWER or RAISE.
4. Starting at the start, follow parent pointers to the goal.

update_obstacles(new obstacle cells)
1. For each cell that is in bounds and currently free:
     a. Mark it occupied and insert it with q_new = infinity.             (3)
     b. For each neighbor whose parent is the occupied cell,
        insert that neighbor with q_new = infinity.
   Ignore cells outside the map and cells that were already occupied.

replan(current vehicle cell; use the original start if none is given)
1. Set the heuristic target to the current vehicle cell.
2. Collect every cell tagged OPEN and rebuild the queue in (k, h_v) order. (5)
3. Pop entries until finding one whose cell is still OPEN, process that cell
   as LOWER or RAISE, and repeat until OPEN is empty. An entry's saved
   priority is not checked against the cell's current k.
4. Record the states processed during step 3.
5. If q(current) is infinite, return an empty path. Otherwise follow parent
   pointers from the current cell to the goal and return that path.
```

The first search and repair use the same `_process_state()` operation. What changes is the intended queue order and the stopping rule; stale entries can violate the intended current-$k$ order during replanning.

## Limits

- **This implementation does not save work with the default heuristic in the simulation.** D* is meant to reuse the earlier cost map, but `replan()` processes 9506 states here, while a new default-heuristic search on the changed map from the same vehicle cell processes 1052. Both paths cost 88.69 cells. Most of those 9506 states are not repair caused by the new obstacle: calling `replan()` without `update_obstacles()` still processes 8757 states. Draining OPEN continues the unfinished first search over the whole map, including cells that the focused order (4) had not reached. The comparison also depends on `heuristic_weight`: at its default value 1, the first search processes only 2043 states; with the weight set to 0 for both planners, the first search processes 7767 states, `replan()` processes 4950, and a new search processes 6169.
- **The code differs from the 1994 algorithm around changed costs and stopping.** In the paper [1], a cost change puts the affected state back on OPEN, and processing stops once $k_\min \geq q(n_v)$ for the robot's state $n_v$. This code's `update_obstacles()` also sets the costs of children whose parent is newly occupied directly to infinity, and `replan()` drains OPEN. Its queue also has the stale-entry behavior measured above instead of maintaining strict $k$ order.
- **Only added obstacles are handled.** `update_obstacles()` changes free cells to occupied cells. It has no operation for removing an obstacle or lowering a move cost.
- **Diagonal moves can cut a corner.** Equation (1) checks only the two end cells. A diagonal move can pass between two occupied cells that touch at a corner.
- **The grid path has sharp turns.** Its directions change in 45° steps, with no vehicle heading or turning radius. The simulation fits a cubic spline through selected path cells and follows it with Pure Pursuit; that smoothing is not part of D*.
- **A cut-off goal gives no path.** If new obstacles separate the vehicle from the goal, the repaired cost at the vehicle remains infinite and path extraction returns an empty list.

```{figure} figures/dstar_repair.svg
:alt: Two copies of the D* simulation map after a new obstacle appears. The left panel shows orange processed cells covering most of the map during replan, largely because the first search continues. The right panel shows a much narrower orange band processed by a new focused search. Both blue paths go from the vehicle's current cell to the goal around the new obstacle and have the same cost.

The changed map from `dstar_path_planning.py`, with 0.5 m cells, `heuristic_weight` 1, the vehicle at the simulation's detection cell (dot), and the goal (star). Orange marks only free cells processed at least once; the panel counts are successful removals from OPEN and also include occupied and clearance cells, so a cell opened again is counted again. Most of the left panel is continued first-search work rather than repair of the new obstacle: `replan()` processes 9506 states, and it processes 8757 even without `update_obstacles()`. A new `DStarPathPlanner` on the changed map processes 1052. Both paths cost 88.69 cells with (1).
```

Stopping earlier would remove one source of extra work, but it would not change the intended queue order of this implementation: its original-D* repair gives $k$ priority and uses the heuristic only to break ties. Focussed D* [2] is a different algorithm that also applies heuristic focus during repair.

## Check your understanding

1. Why does inserting a previously CLOSED cell with an infinite cost make it a RAISE state instead of losing its old cost immediately?

   <details><summary>Answer</summary>

   For a CLOSED cell, (3) sets the key to the smaller of its old cost and the new infinite cost, so the finite old cost remains in $k$. `_insert()` does set $q$ to infinity. When the cell is processed, $k<q$, which identifies the increase and lets D* find the parent chains that depended on the old value.

   </details>

2. Why does the original D* repair put $k$ first, while this implementation's initial search can use $k+h_v$?

   <details><summary>Answer</summary>

   The initial search contains only LOWER propagation, so the distance term can focus it toward the vehicle. The original D* repair [1] mixes LOWER and RAISE states whose conditions use $k_\mathrm{old}$ as a threshold, so it requires increasing $k$ order. This implementation tries to use $h_v$ only between equal keys during repair, although stale entries keep it from achieving strict $k$ order. Other variants need not use this order: Focussed D* [2] also uses a heuristic during repair.

   </details>

3. Why can `replan()` process more states than a new search even though D* was designed to reuse work?

   <details><summary>Answer</summary>

   This `replan()` drains OPEN instead of stopping when the vehicle's cell is settled. Its queue is intended to put $k$ first, with distance only as a tie-breaker, while the new search uses $k+h_v$ and stops at the vehicle cell. On this map, replanning therefore spreads much farther than the focused new search.

   </details>

```{note}
This section has its theory. The code walkthrough, experiments and exercises are added after the code roadmap's Phase 1 ([#131](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131)), when the interfaces they show are stable.
```

## References

1. A. Stentz, "Optimal and Efficient Path Planning for Partially-Known Environments", Proceedings of the IEEE International Conference on Robotics and Automation (ICRA), vol. 4, pp. 3310–3317, 1994. The original D* algorithm on which the repository implementation is based. [PDF](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/stentz_anthony__tony__1994_1/stentz_anthony__tony__1994_1.pdf)
2. A. Stentz, "The Focussed D* Algorithm for Real-Time Replanning", Proceedings of the Fourteenth International Joint Conference on Artificial Intelligence (IJCAI), pp. 1662–1668, 1995. [PDF](https://www.ijcai.org/Proceedings/95-2/Papers/082.pdf)
3. S. Koenig and M. Likhachev, "D* Lite", Proceedings of the Eighteenth National Conference on Artificial Intelligence (AAAI), pp. 476–483, 2002. Later related work; D* Lite is algorithmically different from the original D* used here. [PDF](https://aaai.org/Papers/AAAI/2002/AAAI02-072.pdf)
