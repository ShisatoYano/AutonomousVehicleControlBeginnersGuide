# Chapter 10: Optimal Control

```{note}
This chapter is being written. Some sections already exist, the others are planned.
```

Optimal control for path tracking in Python: LQR, model predictive control (MPC) and MPPI. Linearize and discretize the model of [Chapter 3](/doc/vehicle_model/index.md), and use it to compute the controls that minimize a cost: as a linear model (LQR), as the constraints of an optimization (MPC), and to roll out sampled controls (MPPI).

## Sections

- 10.1 Linearization and Discretization of the Vehicle Model
- 10.2 Linear Quadratic Regulator (LQR): [`lqr_path_tracking`](/src/simulations/path_tracking/lqr_path_tracking)
- [10.3 Model Predictive Control (MPC)](/doc/optimal_control/mpc.md): [`mpc_path_tracking`](/src/simulations/path_tracking/mpc_path_tracking)
- [10.4 Model Predictive Path Integral Control (MPPI)](/doc/optimal_control/mppi.md): [`mppi_path_tracking`](/src/simulations/path_tracking/mppi_path_tracking)
- 10.5 Iterative LQR (iLQR): [`ilqr_path_tracking`](/src/simulations/path_tracking/ilqr_path_tracking)

## The system so far

The geometric controller of [Chapter 4](/doc/path_tracking/index.md) is planned to be swapped for an optimal controller, and the two compared on the same course.

Shown today by `mpc_path_tracking`.

## Before this chapter

[Chapter 4](/doc/path_tracking/index.md), [Chapter 6](/doc/localization/index.md), [Math background](/doc/math_background/index.md): linear algebra, linearization, optimization.
