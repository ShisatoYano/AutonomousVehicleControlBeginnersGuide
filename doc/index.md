# Autonomous Vehicle Control Beginners Guide

Learn autonomous driving by building it: Python simulations and an open textbook of self-driving car algorithms (localization, mapping, path planning, path tracking, perception and control), where the system grows one stage at a time.

[PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) shows each robotics algorithm on its own. This book builds one self-driving system and swaps the algorithms inside it.

**Who this book is for.** Students and engineers who want to understand how a self-driving car decides where it is and how to move, from the equations to running code. You need:

- Python: functions, classes and NumPy arrays
- Math: vectors and matrices, derivatives, and the Gaussian distribution. [Math Background](math_background/index.md) collects what the chapters use

The book is about the algorithms, in a 2D simulation. It does not cover ROS 2 or real hardware (see Autoware below), 3D perception, or deep learning.

![Demos of the simulations: localization with EKF, UKF and particle filter, path tracking with MPPI, path planning with Hybrid A*, and NDT mapping](/doc/_extra/banner.png)

The book starts from a bare world and a vehicle that moves by given commands, and **adds one stage per chapter**: following a course, sensing, localization, mapping, planning, perception and optimal control, then driving among other vehicles and obstacles. Each chapter is planned to end with a runnable "system so far", where the alternative algorithms of a stage are swapped into the same system and compared.

The book is a work in progress: most chapters are planned, and list the simulations that already exist for them. See the [documentation roadmap](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/165) for the plan. Comments and ideas are welcome in the [Book](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/discussions/categories/book) category of Discussions.

To run autonomous driving on real vehicles after this book, look at [Autoware](https://autoware.org/), open-source autonomous driving software built on ROS 2.

```{toctree}
:caption: "Part I: The Base"
:maxdepth: 1

getting_started/index
simulator/index
vehicle_model/index
```

```{toctree}
:caption: "Part II: Building the System"
:maxdepth: 1

path_tracking/index
sensors/index
localization/index
mapping/index
path_planning/index
perception/index
optimal_control/index
```

```{toctree}
:caption: "Part III: Driving Among Others"
:maxdepth: 1

object_tracking/index
obstacle_avoidance/index
lane_change/index
dynamic_vehicle_model/index
```

```{toctree}
:caption: Appendix
:maxdepth: 1

math_background/index
NOTATION
EXAMPLES
ARCHITECTURE
WRITING_GUIDE
exercise_answers/index
ACKNOWLEDGMENTS
```
