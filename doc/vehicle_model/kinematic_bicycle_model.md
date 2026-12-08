# 3.1 Kinematic Bicycle Model

The kinematic bicycle model explained, with its equations, its form at the center of gravity with the slip angle, and the discrete-time update that the Python simulator runs. After this section, you can derive the model from the geometry of a turning car, convert between the steering angle and the yaw rate, move the reference point of the model, and tell how the time step $\Delta t$ affects the simulated motion.

## Problem and intuition

To simulate a vehicle, we need equations that say how its position and heading change when it accelerates and steers. A full model of a car, with its engine, tires and suspension, is far more than the algorithms of this book need. The kinematic bicycle model keeps only the geometry of steering.

**Assumptions.** The model describes a car with front-wheel steering under four assumptions:

1. The vehicle moves on a plane, as a rigid body.
2. The two wheels of each axle are merged into one wheel at the center of the axle, which gives a "bicycle" with a rear and a front wheel.
3. **The wheels don't slip sideways**: each wheel moves in the direction it points.
4. The speed is controlled directly through the acceleration, without modeling the engine or the brakes.

**The idea.** Because neither wheel slips, the rear wheel moves along the body and the front wheel along its own direction, rotated by the steering angle. The lines perpendicular to the two wheels meet at one point, the **instantaneous center of rotation**, and the whole vehicle turns around it. Everything in the model follows from this one picture.

```{figure} figures/bicycle_model.svg
:alt: A bicycle with the rear wheel at the rear axle position and the front wheel the wheelbase L ahead, turned by the steering angle delta. Dashed lines perpendicular to the two wheels meet at the center of rotation, at distance R from the rear axle. The rear axle moves with speed v along a circle of radius R.

The kinematic bicycle model. The lines perpendicular to the wheels meet at the center of rotation, and the rear axle moves on a circle of radius $R = L / \tan\delta$.
```

## Theory

The symbols follow [Notation and Units](../NOTATION.md).

### The model at the rear axle

Let the wheelbase $L$ be the distance between the axles, $\delta$ the steering angle of the front wheel, and $(x, y, \theta)$ the position of the rear axle center and the yaw angle ([Chapter 2](../simulator/index.md)).

The rear axle, the front axle and the center of rotation form a right triangle with the right angle at the rear axle, so the turning radius of the rear axle is

$$
R = \frac{L}{\tan\delta} \tag{1}
$$

The rear axle moves with speed $v$ along this circle, so the yaw angle changes at the rate $\dot\theta = v / R$. With the speed changed by the acceleration $a$, the model is

$$
\dot{x} = v\cos\theta, \qquad
\dot{y} = v\sin\theta, \qquad
\dot{\theta} = \frac{v\tan\delta}{L}, \qquad
\dot{v} = a \tag{2}
$$

The position moves along the heading, the heading turns faster when the vehicle is faster or the steering angle larger, and a straight wheel ($\delta = 0$) gives $R = \infty$: the vehicle goes straight.

The model is written for the **rear axle** on purpose: the rear wheel doesn't steer, so its velocity is always along the body, and the equations stay this simple. The front axle, used by the Stanley controller [2], is $L$ ahead along the heading.

### Steering angle or yaw rate

The simulator of this project doesn't take the steering angle as its input. It takes the **yaw rate** $\omega = \dot\theta$ directly, with the input vector $\mathbf{u} = [a, \omega]^\top$. The two are related by (2):

$$
\omega = \frac{v\tan\delta}{L} \tag{3}
$$

so the model the simulator runs is (2) with $\dot\theta = \omega$. Controllers compute a steering angle, because that is what a driver or an actuator sets, and convert it with (3) before giving it to the vehicle (see equation (4) of the [Stanley section](../path_tracking/stanley.md)).

Both forms describe the same motion while the vehicle moves. They differ at $v = 0$: a stopped vehicle can't turn whatever the steering angle, which (3) gives as $\omega = 0$. The input of the simulator will be unified with the code roadmap ([#108](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/108)).

## Algorithm

The equations (2) are in continuous time, but the simulator moves in steps of $\Delta t$ ([Chapter 2](../simulator/index.md#22-time-and-the-simulation-loop)). The simplest way to turn them into a step is the **Euler method**: assume that the right-hand side stays constant during the step, $\mathbf{x}_{t+1} = \mathbf{x}_t + f(\mathbf{x}_t, \mathbf{u}_t)\,\Delta t$.

The simulator uses a slightly better version: during one step it keeps the heading $\theta_t$ and the acceleration $a_t$ constant, and integrates the speed exactly, so the distance traveled is $v_t \Delta t + \frac{1}{2} a_t \Delta t^2$:

\begin{equation*}
\begin{aligned}
x_{t+1} &= x_t + \left(v_t \Delta t + \tfrac{1}{2} a_t \Delta t^2\right)\cos\theta_t \\
y_{t+1} &= y_t + \left(v_t \Delta t + \tfrac{1}{2} a_t \Delta t^2\right)\sin\theta_t \\
\theta_{t+1} &= \theta_t + \omega_t \Delta t \\
v_{t+1} &= v_t + a_t \Delta t
\end{aligned} \tag{4}
\end{equation*}

Written with the state $\mathbf{x}_t = [x_t, y_t, \theta_t, v_t]^\top$, this is $\mathbf{x}_{t+1} = A(\theta_t)\,\mathbf{x}_t + B(\theta_t)\,\mathbf{u}_t$ with

$$
A(\theta_t) =
\begin{bmatrix}
1 & 0 & 0 & \Delta t\cos\theta_t \\
0 & 1 & 0 & \Delta t\sin\theta_t \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix},
\qquad
B(\theta_t) =
\begin{bmatrix}
\tfrac{1}{2}\Delta t^2\cos\theta_t & 0 \\
\tfrac{1}{2}\Delta t^2\sin\theta_t & 0 \\
0 & \Delta t \\
\Delta t & 0
\end{bmatrix}
$$

This is the form the code uses (`State.motion_model()` in `src/components/state/state.py`). The matrices depend on $\theta_t$, so the model is still nonlinear; the localization filters of [Chapter 6](../localization/index.md) linearize it.

One step of the simulator, as numbered steps:

```text
Given the state x_t = [x_t, y_t, θ_t, v_t] and the input u_t = [a_t, ω_t]
(a controller that computes a steering angle δ converts it to ω_t with (3)):
1. Distance of the step:  d = v_t Δt + a_t Δt² / 2
2. Move along the heading at the start of the step:
   x_{t+1} = x_t + d cos θ_t,  y_{t+1} = y_t + d sin θ_t
3. Turn:                  θ_{t+1} = θ_t + ω_t Δt
4. Change the speed:      v_{t+1} = v_t + a_t Δt
```

## Rear axle and center of gravity

Most textbooks and papers write the model for the **center of gravity** instead of the rear axle [1], because a dynamic model writes its equations of motion at the center of gravity ([Chapter 14](../dynamic_vehicle_model/index.md)). Let the center of gravity be the distance $l_r$ [m] ahead of the rear axle, $(x_c, y_c)$ [m] its position and $v_c$ [m/s] its speed.

```{figure} figures/center_of_gravity.svg
:alt: The body of the bicycle with the rear axle, the center of gravity the distance l_r ahead of it, and the front wheel turned by delta. Dashed lines from the rear axle and from the center of gravity go up toward the center of rotation. The velocity v_c of the center of gravity points off the body by the angle beta, toward the inside of the turn, and its component along the body is v = v_c cos beta.

The center of gravity, $l_r$ ahead of the rear axle. Its velocity $v_c$ is perpendicular to the line from the center of rotation, so it points off the heading by the sideslip angle $\beta$; its component along the body is the speed $v$ of the rear axle, (7).
```

The center of gravity is a point of the same rigid body, so it turns around the same center of rotation. Its velocity is perpendicular to the line from the center of rotation, which is not along the body: the velocity of the center of gravity points off the heading toward the inside of the turn (to the left for $\delta > 0$) by the **sideslip angle** $\beta$ [rad]. Rajamani calls it the "slip angle of the vehicle" [1]. It is the direction of the body's motion, not a slip of the tires: the tires still don't slip, and it is not the slip angle of a tire that [Chapter 14](../dynamic_vehicle_model/index.md) adds. Both velocities, at the rear axle and at the center of gravity, are perpendicular to their lines from the center of rotation, so the angle between the velocities equals the angle between those lines. In the triangle of the rear axle, the center of gravity and the center of rotation, the side along the body is $l_r$ and the side to the center of rotation is $R$, so $\tan\beta = l_r / R$, and with (1)

$$
\beta = \arctan\left(\frac{l_r \tan\delta}{L}\right) \tag{5}
$$

The center of gravity moves with speed $v_c$ in the direction $\theta + \beta$:

$$
\dot{x}_c = v_c\cos(\theta + \beta), \qquad
\dot{y}_c = v_c\sin(\theta + \beta), \qquad
\dot{\theta} = \frac{v_c\cos\beta\,\tan\delta}{L} \tag{6}
$$

The speeds of the two points differ. Every point on the line through the axles has the same velocity component along the body, and at the rear axle that component is the whole velocity, so

$$
v = v_c\cos\beta \tag{7}
$$

**It reduces to the rear-axle form.** Put the reference point on the rear axle, $l_r = 0$. Then (5) gives $\beta = 0$, (7) gives $v_c = v$, and (6) becomes $\dot{x} = v\cos\theta$, $\dot{y} = v\sin\theta$, $\dot\theta = v\tan\delta / L$: the first three equations of (2). For any other $l_r$, (6) and (2) describe the same motion: substituting (7) into the last equation of (6) gives $\dot\theta = v\tan\delta / L$ again, and $(x_c, y_c) = (x + l_r\cos\theta,\; y + l_r\sin\theta)$ moves exactly as (6) says. At the front axle, $l_r = L$, (5) gives $\beta = \delta$: the front wheel moves in the direction it points, as assumption 3 requires.

**When the reference point matters.** The motion is the same, but the numbers that describe it are not:

- **Where errors are measured.** The Stanley controller measures its errors at the front axle ([4.3](../path_tracking/stanley.md)), and the rear wheel feedback controller at the rear axle ([4.4](../path_tracking/rear_wheel_feedback.md)). A lateral error at one point is not the lateral error at another while the vehicle turns.
- **Comparing with a paper.** A paper that writes the model at the center of gravity has a state that is $l_r$ ahead and a speed that is $1 / \cos\beta$ times larger. For a small steering angle, $\beta \approx l_r \delta / L$ is small and the speeds almost agree, but the positions still differ by $l_r$.
- **This simulator** uses the rear-axle form (2) and has no $l_r$. The center-of-gravity form is needed once the dynamics of the vehicle are modeled ([Chapter 14](../dynamic_vehicle_model/index.md)).

## Limits

- **The time step.** Within a step, the vehicle moves on a straight segment along $\theta_t$, while in reality it turns during the whole step. The error is small when the heading changes little in one step, that is when $\omega\,\Delta t$ is small:

  ```{figure} figures/discretization.svg
  :alt: A circle of radius 10 m, the path of a vehicle at 5 m/s and 0.5 rad/s. The positions computed with a time step of 0.1 s stay close to the circle, while those computed with 1.0 s form a polygon whose points are up to 5 m from the exact positions at the same times, and up to 2.6 m from the circle itself.

  One full turn at $v = 5$ m/s and $\omega = 0.5$ rad/s ($R = 10$ m), computed with (4). Compared with the exact position at the same time, the computed position is at most 0.50 m away with $\Delta t = 0.1$ s ($\omega\Delta t = 0.05$ rad), and at most 5.0 m with $\Delta t = 1.0$ s ($\omega\Delta t = 0.5$ rad). The points are closer to the circle itself: at most 0.25 m from it with $\Delta t = 0.1$ s, and 2.6 m with $\Delta t = 1.0$ s.
  ```

  Measuring this error for more time steps shows how it grows. The figure below runs the simulator's update `State.update()` with $a = 0$, where (4) is the plain Euler method, and compares it with the exact position on the circle of (2) at the same time, during one turn:

  ```{figure} figures/discretization_error.svg
  :alt: A log-log plot of the largest distance from the exact position at the same time against the time step, for seven time steps from 0.01 s to 1.0 s. The measured points lie on a straight line of slope one, on top of the dashed line v times delta t. The default time step of 0.1 s is marked, with an error of 0.5 m.

  The largest distance of (4) from the exact position at the same time during one turn, at $v = 5$ m/s and $\omega = 0.5$ rad/s ($R = 10$ m), for $\Delta t$ = 0.01, 0.02, 0.05, 0.1, 0.2, 0.5 and 1.0 s. The errors are 0.05, 0.10, 0.25, 0.50, 1.0, 2.5 and 5.0 m, the distance $v\,\Delta t$ driven in one step.
  ```

  The error is proportional to $\Delta t$: halving the time step halves the error, a first-order method. For this turn, the largest error is the distance driven in one step, $v\,\Delta t$, to two digits. Since $v = R\,\omega$, this is $v\,\Delta t = R\,\omega\Delta t$: relative to the turning radius, the error is $\omega\,\Delta t$, which is why a small $\omega\,\Delta t$ means a small error. With the default $\Delta t = 0.1$ s ($\omega\,\Delta t = 0.05$ rad, so 5% of the radius), the vehicle is at most 0.5 m from where it should be at that time during a full turn of radius 10 m. A smaller $\Delta t$ reduces it at the cost of more steps ([Chapter 2](../simulator/index.md#limits)).
- **No slip means moderate speeds.** In a real car the tires slip sideways, more as the lateral acceleration $v^2 / R$ grows. The kinematic model is good at low speeds and gentle curves, and gets worse in fast, tight turns. [Chapter 14](../dynamic_vehicle_model/index.md) adds the tire slip with a dynamic model and compares the two.
- **No limits in the model.** The equations allow any steering angle and any acceleration. A real vehicle has a maximum steering angle (so a minimum turning radius) and limited acceleration. The simulator clamps the speed between $-10$ km/h and $60$ km/h, and stops the vehicle below $0.5$ km/h; the steering limit is left to the controllers.
- **Reverse driving.** The equations also hold for $v < 0$, driving backward. The simulator allows speeds down to $-10$ km/h.

## Check your understanding

1. A vehicle stands still with its front wheels turned by $\delta = 0.3$ rad. What yaw rate does (3) give? What happens if the simulator is given $\omega = 0.5$ rad/s while the vehicle stands still?

   <details><summary>Answer</summary>

   (3) gives $\omega = 0 \cdot \tan(0.3) / L = 0$: a stopped car can't turn, whatever its steering angle. The update (4) doesn't check this, because step 3, $\theta_{t+1} = \theta_t + \omega_t \Delta t$, doesn't contain the speed: the vehicle turns on the spot by 0.05 rad per step of 0.1 s, which a car with front-wheel steering can't do. This is where the two inputs differ (see "Steering angle or yaw rate"), so a controller should compute $\delta$ and convert it with (3).

   </details>

2. The vehicle drives the same circle of radius 10 m as in the figures of Limits, but at 10 m/s instead of 5 m/s, with the default $\Delta t = 0.1$ s. How far from the exact position can the computed position get during one turn, and which time step brings it back to 0.5 m?

   <details><summary>Answer</summary>

   On this circle, the largest error is the distance driven in one step, $v\,\Delta t$, so it doubles to $10 \cdot 0.1 = 1.0$ m. The yaw rate also doubles to $\omega = v / R = 1$ rad/s, so $\omega\,\Delta t = 0.1$ rad, 10% of the radius. Halving the time step to $\Delta t = 0.05$ s brings it back to 0.5 m, at the cost of twice as many steps.

   </details>

3. Why is the model written for the rear axle and not for the center of gravity, as most textbooks do?

   <details><summary>Answer</summary>

   The rear wheel doesn't steer and doesn't slip, so the velocity of the rear axle always points along the body: the sideslip angle (5) is 0 there, and the speed in (2) is the speed of the reference point. At the center of gravity, the velocity points off the heading by $\beta$, so (6) needs $\beta$ from (5) and a different speed $v_c$, (7). Both forms describe the same motion, so the simpler one is used.

   </details>

```{note}
This section has its theory. The code walkthrough, experiments and exercises are added after the code roadmap's Phase 1 ([#131](https://github.com/ShisatoYano/AutonomousVehicleControlBeginnersGuide/issues/131)), when the interfaces they show are stable.
```

## References

1. R. Rajamani, "Vehicle Dynamics and Control", 2nd ed., Springer, 2012. Chapter 2, kinematic model of lateral vehicle motion.
2. J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking", Technical Report CMU-RI-TR-09-08, Carnegie Mellon University, 2009. [PDF](https://www.ri.cmu.edu/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf)
