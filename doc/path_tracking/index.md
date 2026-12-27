# Chapter 4: Path Tracking

```{note}
This chapter is being written. Sections 4.1 to 4.4 have their theory, and 4.3 also has its code walkthrough, experiments and exercises. Those of the other sections are planned.
```

Path tracking algorithms in Python: generate a smooth course with cubic splines, and steer the vehicle along it with the Pure Pursuit, Stanley and rear wheel feedback controllers, which use the model of [Chapter 3](/doc/vehicle_model/index.md) as geometry, and with a PID controller of the tracking errors for comparison. Section 4.6 computes a speed profile from the course's curvature. Section 4.7 also covers speed control with PID and feedforward.

## Sections

- [4.1 Cubic Spline Course Generation](/doc/path_tracking/cubic_spline.md): [`cubic_spline`](/src/simulations/course/cubic_spline), [`line_arc`](/src/simulations/course/line_arc)
- [4.2 Pure Pursuit](/doc/path_tracking/pure_pursuit.md): [`pure_pursuit_path_tracking`](/src/simulations/path_tracking/pure_pursuit_path_tracking), [`adaptive_pure_pursuit_path_tracking`](/src/simulations/path_tracking/adaptive_pure_pursuit_path_tracking)
- [4.3 Stanley Controller](/doc/path_tracking/stanley.md): [`stanley_path_tracking`](/src/simulations/path_tracking/stanley_path_tracking)
- [4.4 Rear Wheel Feedback Control](/doc/path_tracking/rear_wheel_feedback.md): [`rear_wheel_feedback_tracking`](/src/simulations/path_tracking/rear_wheel_feedback_tracking)
- 4.5 PID Steering Control: [`pid_path_tracking`](/src/simulations/path_tracking/pid_path_tracking)
- 4.6 Speed Profile from the Course's Curvature: [`curvature_speed_profile`](/src/simulations/path_tracking/curvature_speed_profile)
- 4.7 Speed Control with PID and Feedforward: [`speed_pid_control`](/src/simulations/path_tracking/speed_pid_control)

## The system so far

The vehicle follows a course with a geometric controller, using its true state.

Shown today by `pure_pursuit_path_tracking`.

## Before this chapter

[Chapter 3](/doc/vehicle_model/index.md).
