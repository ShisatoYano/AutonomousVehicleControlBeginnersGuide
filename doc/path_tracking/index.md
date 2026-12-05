# Chapter 4: Following a Course

```{note}
This chapter is being written. Sections 4.1 to 4.4 have their theory, and 4.3 also has its code walkthrough, experiments and exercises. Those of the other sections are planned.
```

Path tracking algorithms in Python: generate a smooth course with cubic splines, and steer the vehicle along it with the Pure Pursuit, Stanley and rear wheel feedback controllers, which use the model of [Chapter 3](/doc/vehicle_model/index.md) as geometry, and with a PID controller of the tracking errors for comparison; this chapter also covers speed control with PID and feedforward.

## Sections

- [4.1 Course generation with cubic splines](/doc/path_tracking/cubic_spline.md): [`cubic_spline`](/src/simulations/course/cubic_spline)
- [4.2 Pure Pursuit](/doc/path_tracking/pure_pursuit.md): [`pure_pursuit_path_tracking`](/src/simulations/path_tracking/pure_pursuit_path_tracking), [`adaptive_pure_pursuit_path_tracking`](/src/simulations/path_tracking/adaptive_pure_pursuit_path_tracking)
- [4.3 Stanley](/doc/path_tracking/stanley.md): [`stanley_path_tracking`](/src/simulations/path_tracking/stanley_path_tracking)
- [4.4 Rear wheel feedback](/doc/path_tracking/rear_wheel_feedback.md): [`rear_wheel_feedback_tracking`](/src/simulations/path_tracking/rear_wheel_feedback_tracking)
- 4.5 PID steering control: [`pid_path_tracking`](/src/simulations/path_tracking/pid_path_tracking)
- 4.6 Speed control with PID and feedforward: [`speed_pid_control`](/src/simulations/path_tracking/speed_pid_control)

## The system so far

The vehicle follows a course with a geometric controller, using its true state.

Shown today by `pure_pursuit_path_tracking`.

## Before this chapter

[Chapter 3](/doc/vehicle_model/index.md).
