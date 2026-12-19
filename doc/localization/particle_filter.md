# 6.4 Particle Filter

The particle filter for vehicle localization, with a Python simulation that estimates the vehicle's pose from noisy GNSS positions with 500 weighted particles.

![The vehicle drives a winding course; the GNSS positions are scattered around its path, and a small cloud of particles moves with the vehicle](/src/simulations/localization/particle_filter_localization/particle_filter_localization.gif)

The particle filter keeps its belief about the state $[x, y, \theta, v]^\top$ as a set of weighted samples, the particles, instead of one Gaussian. At each step it moves every particle with the motion model of [Chapter 3](/doc/vehicle_model/index.md), each with its own random noise added to the acceleration and the yaw rate. It then multiplies each particle's weight by the Gaussian likelihood of the GNSS position $(x, y)$ and normalizes the weights. When the effective sample size $1 / \sum_i w_i^2$ falls below half the number of particles, it draws a new set with systematic resampling (multinomial and stratified resampling are also available). The estimate is the weighted mean of the particles, with a circular mean for the heading, and the controller tracks the course with this estimate.

**Run it** from the repository root: `python src/simulations/localization/particle_filter_localization/particle_filter_localization.py` ([code on GitHub](/src/simulations/localization/particle_filter_localization))

```{note}
This section is planned (Part of [#201](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/201)). You can help write it.
```
