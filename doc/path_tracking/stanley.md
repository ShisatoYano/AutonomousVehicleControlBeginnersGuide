% The browser and search result title. The heading below stays short for the sidebar
```{title} 4.3 Stanley Controller for Path Tracking
```

# 4.3 Stanley Controller

The Stanley controller for path tracking explained, with its equations and a Python simulation. The Stanley controller steers a vehicle along a reference course by looking at two errors at the front axle: how far the axle is from the course, and how much the vehicle's heading differs from the course's direction. After this section, you can compute its steering angle by hand and change its gain in the simulation.

## Problem and intuition

A path tracking controller has to decide the steering angle at every time step so that the vehicle follows a given course, such as the one of [4.1](cubic_spline.md). The Stanley controller was used by Stanford's car "Stanley", which won the DARPA Grand Challenge in 2005 [1].

It combines two simple ideas:

- **Align with the course.** If the vehicle points in a different direction from the course, turn the wheels by that difference.
- **Steer back toward the course.** If the front axle is off to one side, turn toward the course. The farther away, the more you turn, but the faster you drive, the less you turn, so the vehicle doesn't swerve at high speed.

Both are measured at the **front axle**, because the front wheels are the ones that steer.

![Stanley controller tracking a course in the simulation](/src/simulations/path_tracking/stanley_path_tracking/stanley_path_tracking.gif)

**Run it** from the repository root: `python src/simulations/path_tracking/stanley_path_tracking/stanley_path_tracking.py` ([code on GitHub](/src/simulations/path_tracking/stanley_path_tracking))

## Theory

The symbols follow [Notation and Units](../NOTATION.md).

**Front axle position.** The vehicle's state $(x, y, \theta, v)$ is given at the rear axle, as in the kinematic bicycle model of [3.1](../vehicle_model/kinematic_bicycle_model.md). The front axle is the wheelbase $L$ ahead along the heading:

$$
x_f = x + L\cos\theta, \qquad y_f = y + L\sin\theta \tag{1}
$$

**Errors.** Let $(x_r, y_r, \theta_r)$ be the point on the course nearest to the front axle and the course's yaw there. The heading error $\theta_e$ and the lateral error $e$ are

$$
\theta_e = \theta - \theta_r, \qquad
e = -\sin\theta\,(x_f - x_r) + \cos\theta\,(y_f - y_r) \tag{2}
$$

$e$ is the front axle's offset from the course point, measured along the vehicle's left direction: it is positive when the axle is on the left of the course.

```{figure} figures/stanley_errors.svg
:alt: The vehicle with its rear axle at (x, y) and its front axle the wheelbase L ahead. The lateral error e is the distance from the nearest course point to the front axle, the heading error theta_e is the angle between the course direction theta_r and the heading theta, and the front wheel is turned by the steering angle delta toward the course.

The errors at the front axle and the steering angle of equation (3). Here the front axle is on the left of the course and the vehicle points to the left of it, so both $e$ and $\theta_e$ are positive and $\delta$ turns right.
```

**Steering law.** The steering angle $\delta$ (positive to the left) is

$$
\delta = -\left(\theta_e + \arctan\frac{k\,e}{v}\right) \tag{3}
$$

- The first term turns the wheels back by the heading error. If the vehicle points 0.1 rad to the left of the course, the wheels turn 0.1 rad to the right.
- The second term steers toward the course. For a small offset, $\arctan(k e / v) \approx k e / v$: the correction grows with the offset and shrinks with the speed. For a large offset it saturates at $\pi/2$, so the vehicle heads straight for the course instead of turning more and more.

The minus sign comes from the sign convention of (2): both errors are positive when the vehicle is to the left of or turned to the left of the course, and the correction turns right. Snider [2] defines the errors with the opposite signs and writes the same law without the minus sign.

**In short**, the Stanley controller is made of three parts: the **heading error** term $\theta_e$, the **cross-track error** term $\arctan(k e / v)$ with its gain $k$ and the speed $v$, and the **front axle** as the point where both errors are measured. It doesn't look ahead along the course, as [Pure Pursuit](pure_pursuit.md) does, and it doesn't use the course's curvature, as [rear wheel feedback](rear_wheel_feedback.md) does. The original paper adds a softening constant for low speed and terms for tire slip and actuator delay; this implementation leaves them out (see Limits).

**Yaw rate.** The vehicle model of this project takes a yaw rate as its input, so the steering angle is turned into a yaw rate with equation (3) of the kinematic bicycle model of [3.1](../vehicle_model/kinematic_bicycle_model.md):

$$
\omega = \frac{v \tan\delta}{L} \tag{4}
$$

**Speed.** The speed follows the course's target speed $v_r$ with a proportional controller, $a = k_v (v_r - v)$.

## Algorithm

```text
At every time step, given the state (x, y, theta, v) at the rear axle:
1. Compute the front axle position with (1)
2. Find the course point nearest to the front axle
3. Compute the heading error and the lateral error with (2)
4. Compute the steering angle with (3), using 0 for the arctan term when v = 0
5. Limit the steering angle to ±MAX_STEER_RAD (1.4 rad), see Limits
6. Compute the yaw rate with (4), and the acceleration from the target speed
```

## Limits

- **Low speed.** $k e / v$ grows without bound as $v \to 0$, so the steering can jump at very low speed. The original paper adds a softening constant, $\arctan(k e / (k_s + v))$ [1]. This implementation has no softening constant, and only skips the term when $v = 0$.
- **Gain tuning.** A small $k$ returns to the course slowly. A large $k$ returns quickly, and with the steering angle limited the vehicle can still track the course: on the course of the simulation, $k = 2.0$ stays within 0.57 m, against 0.60 m at the default $k = 0.5$.
- **Steering angle limit.** (4) uses $\tan\delta$, which changes sign at $\delta = \pm\pi/2$, so an unlimited $\delta$ would make the vehicle turn away from the course. The controller clips $\delta$ to $\pm 1.4$ rad before (4). This is not the steering limit of a real car, which is much smaller; it stays just below $\pi/2$ because near it $\tan\delta$ grows fast enough to turn a moderate steering angle into a very large yaw rate: with the clip at exactly $\pi/2$, $k = 1.0$ diverges to 98 m, while at 1.4 rad it stays within 0.50 m.
- **Lateral error in the vehicle's frame.** (2) measures the offset along the vehicle's left direction, not perpendicular to the course. The two agree when the heading error is small, which is the normal case while tracking.
- **Kinematic model only.** The law ignores tire slip and actuator delay. The paper adds terms for them at high speed [1].

## Where the equations live in the code

The controller is `StanleyController` in `src/components/control/stanley/stanley_controller.py`. Its `update()` runs the six steps of the algorithm:

```{literalinclude} ../../src/components/control/stanley/stanley_controller.py
:language: python
:pyobject: StanleyController.update
```

Equation (1), the front axle position:

```{literalinclude} ../../src/components/control/stanley/stanley_controller.py
:language: python
:pyobject: StanleyController._calculate_front_axle_state
```

Equation (2) is computed by the course, which knows the target point. `error_yaw_rad` is $\theta_e$ and `error_lat_m` is $e$:

```{literalinclude} ../../src/components/course/cubic_spline_course/cubic_spline_course.py
:language: python
:pyobject: CubicSplineCourse.calculate_lonlat_error
```

Equations (3) and (4). `CONTROL_GAIN` is $k$, and `atan2(k e, v)` equals $\arctan(k e / v)$ for $v > 0$:

```{literalinclude} ../../src/components/control/stanley/stanley_controller.py
:language: python
:pyobject: StanleyController._calculate_control_input
```

## Experiments

Run the simulation `src/simulations/path_tracking/stanley_path_tracking/stanley_path_tracking.py`, and change `self.CONTROL_GAIN` in the constructor of `StanleyController` (0.5 by default):

- With 0.1, the vehicle comes back to the course slowly after the curves.
- With 2.0, it comes back quickly, and stays within 0.57 m of the course (0.60 m at the default 0.5).

Before the steering angle was limited, 2.0 drove the vehicle 128 m off the course, because the angle asked for reached 1.87 rad (107°) on the second step, where $\tan\delta$ has changed sign. See Limits.

## Check your understanding

1. The front axle is exactly on the course ($e = 0$), but the vehicle points 0.2 rad to the right of it. What steering angle does (3) give, and which way do the wheels turn?

   <details><summary>Answer</summary>

   Pointing to the right means $\theta_e = -0.2$ rad, and the second term is 0, so $\delta = -(-0.2) = 0.2$ rad: the wheels turn 0.2 rad to the left, back to the course's direction.

   </details>

2. Why does the second term of (3) use $\arctan$ instead of $k e / v$ directly?

   <details><summary>Answer</summary>

   $k e / v$ grows without bound with the offset. $\arctan$ is close to it for a small offset but saturates at $\pi/2$, so for a large offset the vehicle heads straight for the course instead of turning more and more.

   </details>

3. The lateral error $e$ of (2) is measured along the vehicle's left direction. When does it differ noticeably from the perpendicular distance to the course?

   <details><summary>Answer</summary>

   When the heading error $\theta_e$ is large. The offset from the nearest course point is perpendicular to the course, and its component along the vehicle's left direction is the perpendicular distance times $\cos\theta_e$. While tracking, $\theta_e$ is small and the two agree (see Limits).

   </details>

## Exercises

1. A vehicle drives at $v = 5$ m/s with its front axle $e = 1$ m to the left of a straight course, pointing along the course ($\theta_e = 0$). With $k = 0.5$, compute $\delta$ with (3). Then compute it for $v = 1$ m/s. Why does the vehicle steer harder at the lower speed?
2. Add the softening constant $k_s$ of the original paper to `_calculate_control_input()`, and check how the steering behaves when the simulation starts from rest.
3. Run the Pure Pursuit simulation (`src/simulations/path_tracking/pure_pursuit_path_tracking`) on the same course, and compare how closely the two controllers follow the curves.

## References

1. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo and S. Thrun, "Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing", American Control Conference, 2007. [PDF](https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf)
2. J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking", Technical Report CMU-RI-TR-09-08, Carnegie Mellon University, 2009. [PDF](https://www.ri.cmu.edu/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf)
