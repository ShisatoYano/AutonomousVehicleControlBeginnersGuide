"""
pid_controller.py

Author: Lenin Mookiah
"""

from math import tan
from typing import Any


class PidController:
    """
    Controller class using PID steering control for path tracking.

    The steering law is
    delta = -(K_p * e_y + K_i * integral(e_y) + K_d * de_y/dt
              + K_psi * e_psi).

    e_y > 0 when the vehicle is on the left of the course (in the vehicle
    frame), so a positive error steers to the right (delta < 0).

    The lateral and heading errors are measured at the course point nearest
    to the rear axle (the state passed to update), rather than at a shifted
    front-axle state.
    """

    def __init__(self, spec: Any, course: Any = None) -> None:
        """
        Constructor.

        spec: Vehicle specification containing wheel_base_m[m]
        course: Course data and logic object, or None

        SPEED_PROPORTIONAL_GAIN: Speed gain[1/s]
        LATERAL_PROPORTIONAL_GAIN: Lateral proportional gain[rad/m]
        LATERAL_INTEGRAL_GAIN: Lateral integral gain[rad/(m*s)]
        LATERAL_DERIVATIVE_GAIN: Lateral derivative gain[rad*s/m]
        HEADING_PROPORTIONAL_GAIN: Heading proportional gain[rad/rad]
        MAX_STEER_RAD: Limit of |delta|[rad], default 1.4

        The steering law gives any delta the gains ask for, and at +-pi/2
        tan(delta) crosses its singularity, so the yaw rate changes sign and
        the vehicle turns away from the course. The limit stays below pi/2,
        where the tangent keeps its sign and stays finite. It is not the
        steering limit of a real car, which is much smaller.
        """

        self.SPEED_PROPORTIONAL_GAIN = 1.0
        self.LATERAL_PROPORTIONAL_GAIN = 1.0
        # Zero avoids integral windup; the baseline course has no steady-state
        # offset that benefits from an integral term.
        self.LATERAL_INTEGRAL_GAIN = 0.0
        self.LATERAL_DERIVATIVE_GAIN = 0.2
        self.HEADING_PROPORTIONAL_GAIN = 1.5
        self.WHEEL_BASE_M = spec.wheel_base_m
        self.MAX_STEER_RAD = 1.4

        self.course = course
        self.target_course_index = 0
        self.target_accel_mps2 = 0.0
        self.target_steer_rad = 0.0
        self.target_yaw_rate_rps = 0.0
        self.integral_error_lat_m_s = 0.0
        self.previous_error_lat_m: float | None = None

    def update(self, state: Any, time_s: float) -> None:
        """
        Update the path-tracking control inputs.

        state: Vehicle rear-axle state object
        time_s: Simulation interval[s]

        The first update has no previous lateral error, so its derivative is
        zero. For a non-positive interval, neither the derivative history nor
        the integral is updated, and the derivative used is zero.
        """

        if self.course is None:
            return

        self.target_course_index = self.course.search_nearest_point_index(state)
        target_speed_mps = self.course.point_speed_mps(self.target_course_index)
        speed_mps = state.get_speed_mps()
        self.target_accel_mps2 = self.SPEED_PROPORTIONAL_GAIN * (
            target_speed_mps - speed_mps
        )

        _, error_lat_m, error_yaw_rad = self.course.calculate_lonlat_error(
            state, self.target_course_index
        )

        derivative_error_lat_mps = 0.0
        if time_s > 0.0:
            self.integral_error_lat_m_s += error_lat_m * time_s
            if self.previous_error_lat_m is not None:
                derivative_error_lat_mps = (
                    error_lat_m - self.previous_error_lat_m
                ) / time_s
            self.previous_error_lat_m = error_lat_m

        self.target_steer_rad = -(
            self.LATERAL_PROPORTIONAL_GAIN * error_lat_m
            + self.LATERAL_INTEGRAL_GAIN * self.integral_error_lat_m_s
            + self.LATERAL_DERIVATIVE_GAIN * derivative_error_lat_mps
            + self.HEADING_PROPORTIONAL_GAIN * error_yaw_rad
        )
        # Keep |delta| inside the limit, where tan(delta) keeps its sign.
        self.target_steer_rad = max(
            -self.MAX_STEER_RAD, min(self.MAX_STEER_RAD, self.target_steer_rad)
        )
        self.target_yaw_rate_rps = (
            speed_mps * tan(self.target_steer_rad) / self.WHEEL_BASE_M
        )

    def get_target_accel_mps2(self) -> float:
        """Return the acceleration input[m/s2]."""

        return self.target_accel_mps2

    def get_target_steer_rad(self) -> float:
        """Return the steering angle input[rad]."""

        return self.target_steer_rad

    def get_target_yaw_rate_rps(self) -> float:
        """Return the yaw rate input[rad/s]."""

        return self.target_yaw_rate_rps

    def draw(self, axes: Any, elems: list[Any]) -> None:
        """
        Draw controller data.

        axes: Axes object of figure
        elems: List of plot objects
        """

        pass
