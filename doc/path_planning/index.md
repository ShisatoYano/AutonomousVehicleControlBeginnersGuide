# Chapter 8: Path Planning

```{note}
This chapter is being written. Sections 8.1, 8.3 and 8.4 have their theory; their code walkthrough, experiments and exercises are planned. The other sections and the other sampling-based planners (PRM, bidirectional RRT*, Informed RRT*) are planned.
```

Path planning algorithms for autonomous vehicles in Python: find a route from the start to the goal on a map with Dijkstra, A*, Hybrid A*, D*, RRT, RRT*, PRM and optimization-based and learning-based planners.

## Sections

- [8.1 Dijkstra's Algorithm and A* Search](/doc/path_planning/graph_search.md): [`dijkstra_path_planning`](/src/simulations/path_planning/dijkstra_path_planning), [`astar_path_planning`](/src/simulations/path_planning/astar_path_planning), [`astar_bidirectional_path_planning`](/src/simulations/path_planning/astar_bidirectional_path_planning)
- 8.2 Search with the Vehicle's Motion: Hybrid A*: [`astar_hybrid_path_planning`](/src/simulations/path_planning/astar_hybrid_path_planning)
- [8.3 Replanning: D*](/doc/path_planning/dstar.md): [`dstar_path_planning`](/src/simulations/path_planning/dstar_path_planning)
- [8.4 Rapidly-Exploring Random Trees: RRT and RRT*](/doc/path_planning/rrt.md): [`rrt_path_planning`](/src/simulations/path_planning/rrt_path_planning), [`rrt_star_path_planning`](/src/simulations/path_planning/rrt_star_path_planning)
- Other sampling-based planners, not written yet: PRM, bidirectional RRT*, Informed RRT*: [`prm_path_planning`](/src/simulations/path_planning/prm_path_planning), [`rrt_star_bidirectional_path_planning`](/src/simulations/path_planning/rrt_star_bidirectional_path_planning), [`informed_rrt_star_path_planning`](/src/simulations/path_planning/informed_rrt_star_path_planning)
- 8.5 Optimization and Smoothing: gradient descent, elastic bands: [`gradient_path_planning`](/src/simulations/path_planning/gradient_path_planning), [`elastic_bands_path_planning`](/src/simulations/path_planning/elastic_bands_path_planning)
- 8.6 Nature-Inspired and Learning-Based Planning: GA, PSO, ACO, Q-learning: [`ga_path_planning`](/src/simulations/path_planning/ga_path_planning), [`pso_path_planning`](/src/simulations/path_planning/pso_path_planning), [`aco_path_planning`](/src/simulations/path_planning/aco_path_planning), [`q_learning_path_planning`](/src/simulations/path_planning/q_learning_path_planning)

## The system so far

A planner computes the course that the vehicle follows. Today the planners run on their own maps; the full loop comes with the navigation stack ([#115](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/115)).

Shown today by `astar_path_planning`.

## Before this chapter

[Chapter 3](/doc/vehicle_model/index.md) (for Hybrid A*), [Chapter 7](/doc/mapping/index.md).
