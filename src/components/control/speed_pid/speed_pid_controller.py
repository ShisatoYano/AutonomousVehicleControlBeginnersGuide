"""speed_pid_controller.py

Author: Lenin Mookiah"""

from math import sin


GRAVITY_MPS2 = 9.81


class SpeedPidController:
    """Calculate a longitudinal acceleration command with PID feedback.

    The controller uses

        e = target_speed_mps - speed_mps
        a_cmd = a_ff + kp * e + ki * integral(e dt) + kd * de/dt
        a_ff = target_accel_mps2 + GRAVITY_MPS2 * sin(slope_rad)

    The derivative is zero on the first call because there is no previous
    error. The vehicle model and command interface will change in #108, so the
    drivetrain plant stays in the simulation rather than this component.

    Sign convention: a positive slope is uphill; positive acceleration is
    forward.
    """

    def __init__(
        self, kp: float, ki: float, kd: float, use_feedforward: bool
    ) -> None:
        """Initialize the controller.

        kp: Proportional gain[(m/s2)/(m/s)]
        ki: Integral gain[(m/s2)/(m)]
        kd: Derivative gain[(m/s2)/(m/s2)]
        use_feedforward: Include target acceleration and slope compensation
        """

        if kp < 0.0 or ki < 0.0 or kd < 0.0:
            raise ValueError("PID gains must be non-negative")

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.use_feedforward = use_feedforward
        self._integral_error_m = 0.0
        self._previous_error_mps: float | None = None

    def update(
        self,
        target_speed_mps: float,
        target_accel_mps2: float,
        speed_mps: float,
        slope_rad: float,
        time_s: float,
    ) -> float:
        """Return the commanded forward acceleration[m/s2].

        target_speed_mps: Reference speed[m/s]
        target_accel_mps2: Time derivative of the reference speed[m/s2]
        speed_mps: Measured vehicle speed[m/s]
        slope_rad: Road slope angle[rad], positive uphill
        time_s: Time since the previous update[s]

        The rectangular integral is the sum of ``error * time_s``. The
        derivative is ``(error - previous_error) / time_s`` and is zero on
        the first call.
        """

        if time_s <= 0.0:
            raise ValueError("time_s must be positive")

        error_mps = target_speed_mps - speed_mps
        self._integral_error_m += error_mps * time_s

        derivative_error_mps2 = 0.0
        if self._previous_error_mps is not None:
            derivative_error_mps2 = (
                error_mps - self._previous_error_mps
            ) / time_s
        self._previous_error_mps = error_mps

        feedforward_accel_mps2 = 0.0
        if self.use_feedforward:
            feedforward_accel_mps2 = (
                target_accel_mps2 + GRAVITY_MPS2 * sin(slope_rad)
            )

        return (
            feedforward_accel_mps2
            + self.kp * error_mps
            + self.ki * self._integral_error_m
            + self.kd * derivative_error_mps2
        )
