# Chapter 3: Vehicle Model: How a Car Moves

The vehicle model of the book: the kinematic bicycle model, with its equations, derivation and discretization. To simulate a vehicle, we need equations that say how its position and heading change when it accelerates and steers. This chapter derives the **kinematic bicycle model**, the motion model that every later chapter uses: the path tracking controllers as geometry, the localization filters with noise, the planners as a constraint, and the optimal controllers in a linearized form. It then turns the model into the discrete-time update that the simulator runs, and shows where the model stops being valid.

![The vehicle of the simulator moving in the world](visualize_vehicle.gif)

## Sections

- [3.1 Kinematic Bicycle Model](/doc/vehicle_model/kinematic_bicycle_model.md)

## How later chapters use this model

The equation numbers are those of [3.1](/doc/vehicle_model/kinematic_bicycle_model.md).

| Chapter | How the model is used |
|---|---|
| [4 Following a course](../path_tracking/index.md) | As geometry: (1) and (3) relate the curve to drive to the steering angle |
| [6 Localization](../localization/index.md) | As the prediction step, (4) with noise on the input, and its Jacobians |
| [8 Planning a route](../path_planning/index.md) | As a constraint: Hybrid A* only expands motions the vehicle can drive |
| [10 Optimal control](../optimal_control/index.md) | Linearized around the course, and as the constraint of MPC |
| [14 Driving faster](../dynamic_vehicle_model/index.md) | Replaced by a dynamic model with tire slip |

The vehicle's code (its state, the drawing of its body and tires, and the specification of its size) will change with the code roadmap ([#108](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/108), [#121](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/121)). Its walkthrough is added to this chapter after those changes. Until then, the examples `visualize_vehicle.py` and `visualize_vehicle_zoom.py` in this folder show how a vehicle is put in the world.
