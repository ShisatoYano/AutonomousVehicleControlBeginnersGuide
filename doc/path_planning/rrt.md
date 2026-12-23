# 8.4 Rapidly-Exploring Random Trees: RRT and RRT*

RRT and RRT* (RRT-star) path planning explained, with their equations and a Python simulation: how a random tree finds a path, and how RRT* makes it shorter. RRT grows a tree of straight segments from the start toward random points until a branch reaches the goal. RRT* grows the same tree, but keeps reconnecting it so that its branches get shorter. After this section, you can follow one step of each algorithm by hand, say why the path of RRT has detours and what RRT* does about them, and tell which result you can expect when a planner stops after a fixed number of samples.

## Problem and intuition

[Section 8.1](graph_search.md) cut the map into cells and searched through them one by one. That works well when the plan is only a position on a map. It gets expensive when more has to be planned: on the map of 8.1, adding 72 headings of the vehicle (one every 5°) turns 8408 free cells into about 605,000 nodes. Every quantity added to the plan multiplies the number of cells again.

A sampling-based planner doesn't list the places the vehicle could be. It picks points of the map at random, and only asks one question about the map: **is the straight segment between these two points free?** The points it keeps and the segments between them are its graph, built while it searches.

The Rapidly-exploring Random Tree (RRT) [1] is one of the simplest of these planners. It starts with a tree that has one node, the start, and repeats one step: pick a random point, find the node of the tree that is nearest to it, and grow a short branch from that node toward the point. When a branch comes close to the goal, the path is read off the tree, from the goal back to the start.

The path that comes out is free of collisions, but it wanders, because every branch was grown toward a random point. RRT* [2] repairs the tree while it grows. Each new node looks at the nodes around it and asks two questions: which of them is the best one to come from, and which of them would be better off coming from me?

![The tree of RRT* growing over a map with obstacles; the first path to the goal stays dashed while the current path gets shorter](/src/simulations/path_planning/rrt_star_path_planning/rrt_star_search.gif)

*The search of the RRT\* simulation. The tree spreads over the map, the first path (dashed) has detours, and later samples shorten it.*

In this section a node is a point on the map, so the plan has no heading yet, as in 8.1. The same idea works with more dimensions, which is where sampling pays off most.

**Run it** from the repository root: `python src/simulations/path_planning/rrt_path_planning/rrt_path_planning.py` ([code on GitHub](/src/simulations/path_planning/rrt_path_planning)). RRT* is `python src/simulations/path_planning/rrt_star_path_planning/rrt_star_path_planning.py` ([code on GitHub](/src/simulations/path_planning/rrt_star_path_planning)).

## Theory

### A tree of points

A node of the tree is a point $\mathbf{p} = [x, y]^\top$ in the global frame, in m. Each node except the start has one **parent**, the node it is reached from. Following the parents from any node leads back to the start, so each node has exactly one path.

As in 8.1, $c$ is the cost of a move and $g$ is the cost from the start, now in meters instead of cells. The cost of the move between two points is the distance between them,

$$
c(\mathbf{p}, \mathbf{p}') = \lVert \mathbf{p}' - \mathbf{p} \rVert \tag{1}
$$

and $g(\mathbf{p})$ is the length of the path through the tree from the start to $\mathbf{p}$, with $g = 0$ at the start. A move is allowed only if the whole segment is free.

### RRT: one step of the tree

One iteration does this, with the names of the figure below (left):

1. **Sample.** Pick a random point $\mathbf{p}_\mathrm{rand}$, with the same probability everywhere on the map.
2. **Find the nearest node.** $\mathbf{p}_\mathrm{nearest}$ is the node of the tree with the smallest distance to $\mathbf{p}_\mathrm{rand}$.
3. **Take a step.** Go from $\mathbf{p}_\mathrm{nearest}$ straight toward $\mathbf{p}_\mathrm{rand}$, but not farther than the step size $d_\mathrm{step}$ (in m):

$$
\mathbf{p}_\mathrm{new} = \mathbf{p}_\mathrm{nearest}
+ \min\left(d_\mathrm{step},\ \lVert \mathbf{p}_\mathrm{rand} - \mathbf{p}_\mathrm{nearest} \rVert\right)
\frac{\mathbf{p}_\mathrm{rand} - \mathbf{p}_\mathrm{nearest}}{\lVert \mathbf{p}_\mathrm{rand} - \mathbf{p}_\mathrm{nearest} \rVert} \tag{2}
$$

If $\mathbf{p}_\mathrm{rand}$ is the same point as $\mathbf{p}_\mathrm{nearest}$, there is no direction to go in, and the iteration is skipped.

4. **Check and connect.** If the segment from $\mathbf{p}_\mathrm{nearest}$ to $\mathbf{p}_\mathrm{new}$ is free, $\mathbf{p}_\mathrm{new}$ joins the tree with $\mathbf{p}_\mathrm{nearest}$ as its parent. Otherwise the sample is thrown away.

The cost of the new node follows from its parent:

$$
g(\mathbf{p}_\mathrm{new}) = g(\mathbf{p}_\mathrm{nearest}) + c(\mathbf{p}_\mathrm{nearest}, \mathbf{p}_\mathrm{new}) \tag{3}
$$

RRT never uses this number. It is written here because RRT* does.

```{figure} figures/rrt_star_one_step.svg
:alt: Three copies of the same small tree. On the left, RRT adds a new node one step from the nearest node toward a random point. In the middle, RRT* connects the same new node to a different node inside a dashed circle, one with a shorter path from the start. On the right, a node above the new one drops its old edge and is connected to the new node, and its cost and the cost of the node behind it go down.

The same new node in RRT and RRT*. Before this step, both have the same tree, with edges as RRT makes them. The numbers are the costs $g$ in m, with $d_\mathrm{step} = 1$ m and $r_\mathrm{near} = 2$ m. Blue edges are added in the step, the dotted red edge is removed. RRT connects $\mathbf{p}_\mathrm{new}$ to the nearest node, at a cost of 3.83. RRT* finds a neighbor that gives 3.37, and then reconnects a node that becomes cheaper through $\mathbf{p}_\mathrm{new}$. The node behind it gets cheaper too, without changing its parent.
```

### Why the tree spreads out

Step 2 is what makes the tree explore. Think of the part of the map that is closer to one node than to all the others, its Voronoi region. The node is extended when a sample falls into that part, so the larger the part, the more often the node is chosen. A node in the middle of the tree is surrounded by other nodes and owns a small part. A node at the edge of the tree owns all the empty space in front of it. So most steps grow the tree into places it hasn't visited. LaValle explains the rapid exploration this way [1].

A tree that spreads everywhere doesn't hurry to the goal. A common addition is the **goal bias** [4]: with a small probability, 0.05 in the code, the sample is the goal itself instead of a random point. These steps pull the tree toward the goal. Too many of them would waste the search: with a wall in the way, they run into the wall again and again, and the tree grows less elsewhere.

### RRT*, part 1: choose the parent

The parent in RRT is the nearest node, and nearest means nearest to the sample. Nothing says that this node has a short path from the start. RRT* [2] looks at all the **neighbors** of the new node, the nodes within a radius $r_\mathrm{near}$ (in m) of $\mathbf{p}_\mathrm{new}$, and takes the one that gives the new node the lowest cost:

$$
g(\mathbf{p}_\mathrm{new}) = \min_{\mathbf{p}} \left[\, g(\mathbf{p}) + c(\mathbf{p}, \mathbf{p}_\mathrm{new}) \,\right] \tag{4}
$$

The minimum is over $\mathbf{p}_\mathrm{nearest}$ and the neighbors whose segment to $\mathbf{p}_\mathrm{new}$ is free. The position of the new node doesn't change, only where it is connected. In the middle of the figure, the nearest node would give $2.83 + 1.00 = 3.83$ m. The neighbor below is farther away, 1.54 m, but its own path is short: $1.83 + 1.54 = 3.37$ m.

### RRT*, part 2: rewire the neighbors

The new node may also be a shortcut for nodes that are already in the tree. For every neighbor $\mathbf{p}$ with a free segment, RRT* compares the cost it has with the cost it would have through the new node:

$$
g(\mathbf{p}_\mathrm{new}) + c(\mathbf{p}_\mathrm{new}, \mathbf{p}) < g(\mathbf{p}) \tag{5}
$$

If (5) holds, the neighbor drops its old parent and takes $\mathbf{p}_\mathrm{new}$ as its new one. This is **rewiring**. Everything behind that neighbor gets cheaper by the same amount, because its paths run through it. On the right of the figure, one node is rewired and goes from 4.95 to 4.75 m, and the node behind it from 5.93 to 5.73 m.

Rewiring only ever lowers a cost, so the path to a node never gets longer later.

### The path to the goal, and when to stop

A node can be joined to the goal $\mathbf{p}_\mathrm{goal}$ if it is close enough and the last segment is free. The length of the path found is the shortest way to finish:

$$
C = \min_{\mathbf{p}} \left[\, g(\mathbf{p}) + c(\mathbf{p}, \mathbf{p}_\mathrm{goal}) \,\right] \tag{6}
$$

over all nodes that can be joined to the goal. Going on after the first path rarely helps RRT, since its edges never change, so it stops there. For RRT* the first path is only the beginning. Every further sample can lower some $g(\mathbf{p})$ in (6) or add a better last node, so $C$ goes down or stays the same.

## RRT vs RRT*

Every run has a **seed**, a number that fixes the sequence of random points. With the same seed, the two algorithms place the same nodes: (2) depends on where the nodes are, not on how they are connected. Only the edges differ. So both reach the goal at the same iteration, and everything that RRT* gains comes from the two parts above.

```{figure} figures/rrt_vs_rrt_star.svg
:alt: Two maps with a wall that has a gap near its top, and a plot below. On the left, the tree of RRT has crooked branches and its path makes a large detour to the gap. On the right, the branches of RRT* fan out from the start almost straight, and its path to the gap is more direct. In the plot, the length of the RRT* path goes down in steps for five seeds and stays above the dashed line of the shortest path, while each square of RRT lies above the beginning of its curve.

RRT and RRT* on a 10 m × 10 m map with a wall and a 1 m gap, with $d_\mathrm{step} = 0.5$ m, $r_\mathrm{near} = 1$ m and cells of 0.25 m. Top: the trees and the paths for seed 0. Bottom: the length of the path against the iteration, for seeds 0 to 4. Each square is where RRT reaches the goal and stops. RRT* has its first path at the same iteration and shortens it until iteration 600. Both planners are the ones of the repository.
```

| Seed | RRT, stops at the first path | RRT*, its first path | RRT*, after 600 iterations |
|---|---|---|---|
| 0 | 16.48 m | 12.98 m | 11.58 m |
| 1 | 13.24 m | 11.92 m | 11.11 m |
| 2 | 17.26 m | 14.63 m | 12.21 m |
| 3 | 12.25 m | 11.02 m | 10.85 m |
| 4 | 14.14 m | 12.48 m | 11.10 m |

The shortest path on this map is 10.21 m long and bends at the two lower corners of the gap. RRT is 20 to 69 % above it. The first path of RRT* is already shorter than that of RRT, and the samples after it take more away, down to 6 to 20 % above the shortest path. None of the five runs has reached the shortest path after 600 iterations.

## Algorithm

```text
Input: the map, the start, the goal, d_step, r_near, the number of iterations

1. Put the start in the tree with g = 0
2. Repeat for the given number of iterations:
   a. p_rand = the goal with a small probability, else a random point
   b. p_nearest = the node nearest to p_rand
   c. p_new = one step from p_nearest toward p_rand                    (2)
      If the segment from p_nearest to p_new is not free, go to the next iteration
   d. RRT:  the parent of p_new is p_nearest
      RRT*: the parent of p_new is the node with the lowest cost       (4)
            among p_nearest and the neighbors within r_near
   e. RRT* only: for each neighbor p within r_near with a free segment
        if g(p_new) + c(p_new, p) < g(p):                              (5)
          the parent of p becomes p_new
          lower g of p and of all the nodes behind it
   f. If p_new is close to the goal and the segment between them is free,
      a path is found.
      RRT:  stop and go to 3
      RRT*: remember p_new as a possible last node, and go on
3. If no path was found, report it.
   RRT:  the path goes from p_new to the goal
   RRT*: the path goes to the goal from the remembered node with the
         lowest total cost                                             (6)
   Follow the parents back to the start and reverse the list
```

## Limits

**Of random trees**

- **No answer is not "no path".** If a path with some room around it exists, the probability that RRT has found one goes to 1 as the number of samples grows. This is called **probabilistic completeness**, and RRT* has it too [2]. It doesn't say how many samples are enough. A search that ends without a path can't tell you whether there is none. The search of 8.1 can: when open is empty, there is no path on its grid.
- **More samples don't repair RRT.** Keeping RRT running and taking the best path it ever finds doesn't lead to the shortest path. Under mild conditions on the map, its cost settles above the minimum with probability one [2].
- **The result is random.** Another seed gives another path. In the table above, RRT returns anything from 12.25 to 17.26 m for the same problem.
- **The path has corners.** The vehicle is a point that can turn on the spot, as in 8.1. Obstacles have to be grown by a clearance first, and the path has to be smoothed before a vehicle follows it.
- **Narrow gaps.** A step gets through a gap only if the nearest node and the sample line up with it. The narrower the gap, the fewer samples do that.

The last limit can be measured. In the figure below, only the width of the gap changes:

```{figure} figures/rrt_narrow_gap.svg
:alt: A plot of the iterations that RRT needs to reach the goal for gaps of 2, 1, 0.5 and 0.25 m, with one dot per run. Crosses above the limit of 500 mark the runs that did not reach the goal: none for the two wide gaps, 3 of 21 for 0.5 m and about half, 11 of 21, for 0.25 m. The median rises from 143 to 179 to 229 iterations for the three wider gaps, and the gap of 0.25 m has no median line.

Iterations until RRT reaches the goal, on the map of the previous figure with cells of 0.125 m and the middle of the gap at $y = 7.5$ m, for seeds 0 to 20, $d_\mathrm{step} = 0.5$ m and at most 500 iterations. A run that didn't reach the goal (red cross) is counted in the median as longer than all the runs that did. The gap of 0.25 m has no median line: about half of its runs didn't arrive, so other seeds could put the median on either side of the limit.
```

With a gap of 2 m, the median is 143 iterations, and with 1 m it is 179. With 0.5 m the median is 229 and 3 of the 21 runs don't arrive within 500 iterations. With 0.25 m, about half of the runs don't arrive (11 of 21). The spread matters as much as the median: with a gap of 0.25 m one run arrives after 127 iterations. On a real map, the width that counts is what is left of the gap after the obstacles are grown by the clearance.

**When does RRT\* reach the shortest path?**

Karaman and Frazzoli proved that the cost of RRT* converges to the minimum as the number of samples goes to infinity, a property called **asymptotic optimality** [2]. The proof is for a radius that shrinks as the tree gets denser. For a tree with $m$ nodes in the plane,

$$
r_\mathrm{near} = \min\left( \gamma \sqrt{\frac{\log m}{m}},\ d_\mathrm{step} \right) \tag{7}
$$

where $\gamma$ is a constant, in meters, that has to be large enough for the free area of the map. A later paper found a gap in this proof, and gave a new one for a radius that shrinks more slowly, with the exponent $1/3$ instead of $1/2$ in the plane [3].

The planner of the repository uses a **fixed** radius, $r_\mathrm{near} = 2\,d_\mathrm{step}$ by default, while (7) is never larger than $d_\mathrm{step}$. These proofs are for the shrinking radius, so they don't tell us whether this code reaches the shortest path, and this book doesn't claim it. What the code does is measured in [RRT vs RRT*](#rrt-vs-rrt): the path gets shorter with more iterations, and after 600 of them it is still longer than the shortest one. A fixed radius also has a price: in a denser tree more nodes are inside it, so each iteration has more segments to check. The radius (7) shrinks to keep that number low.

**What the code of the repository does**

| | `RrtPathPlanner` | `RrtStarPathPlanner` |
|---|---|---|
| Stops | At the first path, or after `max_iterations` | After `max_iterations`. With `stop_at_first_solution=True`, at the first path |
| Radius $r_\mathrm{near}$ | none | `rewire_radius`, $2\,d_\mathrm{step}$ if it isn't given |
| Joins a new node to the goal | If it is closer than $2\,d_\mathrm{step}$ and the segment is free | The same |
| Goal bias | `goal_sample_rate`, 0.05 by default | The same |

- **A path that doesn't reach the goal.** When no path is found, both planners print a message and return the path to the node closest to the goal. Check that the last point is the goal before you use the path.
- **Samples in obstacles.** The random points are drawn from the whole map, also inside obstacles, as in LaValle's paper [1]. Karaman and Frazzoli [2] draw them from the free space only. A point inside an obstacle can still be used: the step toward it is short and may end before the obstacle.
- **The map is a grid.** The nodes can be anywhere, but the collision check looks up every cell that a segment touches in the occupancy grid of [Chapter 7](../mapping/index.md).
- **The path is thinned out.** The planner saves at most 20 points of the path, and the simulation draws a cubic spline ([4.1](../path_tracking/cubic_spline.md)) through them. Neither is checked for collisions again. The clearance of 1.5 m in the simulation is the margin for it.
- **Different step sizes.** The simulation of RRT runs with $d_\mathrm{step} = 0.5$ m and the one of RRT* with 1 m. Don't compare their path lengths to judge the algorithms. The figure above uses the same step for both.

## Check your understanding

1. RRT extends the node nearest to a random point. What would happen to the tree if it extended a randomly chosen node in a random direction instead?

   <details><summary>Answer</summary>

   The tree would stay crowded around the start, as LaValle saw in his simulations [1]. Most nodes are in the part of the map the tree already covers, so a randomly chosen node is usually there, and its new branch ends among the others instead of in the empty space.

   </details>

2. Suppose RRT* chose the parent of each new node with (4), but never rewired. With the same seed, would it reach the goal at another iteration? Could its path still get shorter after the first one?

   <details><summary>Answer</summary>

   It would reach the goal at the same iteration, because rewiring changes edges and (2) doesn't use them. The path could still get shorter, but only when a new node is a better last node in (6). A node already in the tree would keep its parent, so its cost $g$ would never go down. With rewiring, a sample near any part of the path can shorten it.

   </details>

3. The path of RRT* hasn't become shorter during the last 100 iterations. Can you conclude that it is the shortest path?

   <details><summary>Answer</summary>

   No. The length only drops when a sample happens to fall where it helps, so it stays the same for a while and then drops again. In the figure, the length for seed 0 stays at 12.8 m for almost 100 iterations and then drops by more than a meter before iteration 600. The proofs of optimality are about the number of samples going to infinity, with a radius that shrinks, and say nothing about a search that has stopped changing for a while.

   </details>

```{note}
This section has its theory. The code walkthrough, experiments and exercises are added after the code roadmap's Phase 1 ([#131](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131)), when the interfaces they show are stable.
```

## References

1. S. M. LaValle, "Rapidly-Exploring Random Trees: A New Tool for Path Planning", Technical Report TR 98-11, Computer Science Department, Iowa State University, 1998. The paper that introduced RRT. [PDF](https://lavalle.pl/papers/Lav98c.pdf)
2. S. Karaman and E. Frazzoli, "Sampling-based algorithms for optimal motion planning", The International Journal of Robotics Research, vol. 30, no. 7, pp. 846–894, 2011. The paper that introduced RRT*, with the proofs for RRT and RRT*. [DOI](https://doi.org/10.1177/0278364911406761), [free version](https://arxiv.org/abs/1105.1186)
3. K. Solovey, L. Janson, E. Schmerling, E. Frazzoli and M. Pavone, "Revisiting the Asymptotic Optimality of RRT*", IEEE International Conference on Robotics and Automation (ICRA), pp. 2189–2195, 2020. [DOI](https://doi.org/10.1109/ICRA40945.2020.9196553), [free version](https://arxiv.org/abs/1909.09688)
4. S. M. LaValle, "Planning Algorithms", Cambridge University Press, 2006. Section 5.5 covers rapidly exploring trees. [Free online](https://lavalle.pl/planning/)
