"""
aeb_controller.py

Author: Lenin Mookiah
"""

from math import inf, isinf
from pathlib import Path
import sys
from typing import Any

sys.path.append(str(Path(__file__).absolute().parent) + "/../pure_pursuit")
from pure_pursuit_controller import PurePursuitController


# Include a small buffer beside the vehicle when deciding whether a point is
# in its lane. This avoids missing an obstacle whose edge is just outside the
# nominal vehicle width.
LANE_MARGIN_M = 0.5


class AebController:
    """
    Automatic emergency braking controller based on time to collision.

    This learning example handles standing obstacles only: TTC uses the
    vehicle's own speed, not closing speed. Moving obstacles require tracking
    and are out of scope (see #379). It checks a straight corridor along the
    vehicle's heading, matching the straight road used by the simulation.

    For gap d[m], speed v[m/s], and braking deceleration a_brake[m/s2]:

        TTC = d / v
        stopping distance = v^2 / (2 * a_brake)
        latest safe TTC threshold = v / (2 * a_brake)

    Pure Pursuit supplies normal acceleration and steering. When the measured
    TTC falls below the threshold, braking is latched until the vehicle stops.
    Latching makes the emergency stop easy to understand and prevents the
    normal speed controller from starting the vehicle again after it stops.
    """

    def __init__(
        self,
        spec: Any,
        course: Any,
        sensors: Any,
        ttc_threshold_s: float,
        brake_decel_mps2: float,
    ) -> None:
        """
        Construct the AEB controller.

        spec: Vehicle specification whose width_m is half of the body's width[m]
        course: Course data and logic object used by Pure Pursuit
        sensors: Sensors object containing the vehicle's LiDAR
        ttc_threshold_s: TTC below which emergency braking starts[s]
        brake_decel_mps2: Positive magnitude of emergency deceleration[m/s2]
        """

        if ttc_threshold_s <= 0.0:
            raise ValueError("ttc_threshold_s must be positive")
        if brake_decel_mps2 <= 0.0:
            raise ValueError("brake_decel_mps2 must be positive")

        self.pure_pursuit = PurePursuitController(spec, course)
        self.sensors = sensors
        self.ttc_threshold_s = ttc_threshold_s
        self.brake_decel_mps2 = brake_decel_mps2
        self.lane_half_width_m = spec.width_m + LANE_MARGIN_M
        self.vehicle_front_m = spec.f_edge_m

        lidar_params = sensors.lidar.params
        self.sensor_lon_m = lidar_params.INST_LON_M
        self.sensor_lat_m = lidar_params.INST_LAT_M
        self.sensor_yaw_rad = lidar_params.INST_YAW_RAD

        self.ttc_s = inf
        self.target_accel_mps2 = 0.0
        self.braking = False

    def _nearest_gap_m(self) -> float:
        """Return the nearest in-lane gap ahead[m], or infinity if absent."""

        point_x_values_m: list[float] = []
        for point in self.sensors.get_point_cloud_from_lidar():
            point_x_m, point_y_m = point.get_transformed_data(
                self.sensor_lon_m,
                self.sensor_lat_m,
                self.sensor_yaw_rad,
                0.0,
                0.0,
                0.0,
            )
            point_x_m = float(point_x_m)
            point_y_m = float(point_y_m)

            # Only points beyond the front edge, within the lane, count.
            if (
                point_x_m > self.vehicle_front_m
                and abs(point_y_m) <= self.lane_half_width_m
            ):
                point_x_values_m.append(point_x_m)

        if not point_x_values_m:
            return inf
        return min(point_x_values_m) - self.vehicle_front_m

    def update(self, state: Any, time_s: float) -> None:
        """
        Update path tracking, TTC, and the acceleration command.

        state: Vehicle state object whose speed is in m/s
        time_s: Simulation interval[s]
        """

        self.pure_pursuit.update(state, time_s)

        speed_mps = state.get_speed_mps()
        gap_m = self._nearest_gap_m()
        self.ttc_s = gap_m / speed_mps if speed_mps > 0.0 else inf
        if self.ttc_s < self.ttc_threshold_s:
            self.braking = True

        if not self.braking:
            self.target_accel_mps2 = self.pure_pursuit.get_target_accel_mps2()
        elif speed_mps <= 0.0:
            self.target_accel_mps2 = 0.0
        elif time_s > 0.0:
            # Do not let one discrete simulation step drive the speed below
            # zero, because State otherwise permits reverse motion.
            self.target_accel_mps2 = -min(
                self.brake_decel_mps2, speed_mps / time_s
            )
        else:
            self.target_accel_mps2 = -self.brake_decel_mps2

    def get_target_accel_mps2(self) -> float:
        """Return the acceleration input[m/s2]."""

        return self.target_accel_mps2

    def get_target_steer_rad(self) -> float:
        """Return the Pure Pursuit steering angle input[rad]."""

        return self.pure_pursuit.get_target_steer_rad()

    def get_target_yaw_rate_rps(self) -> float:
        """Return the Pure Pursuit yaw rate input[rad/s]."""

        return self.pure_pursuit.get_target_yaw_rate_rps()

    def get_ttc_s(self) -> float:
        """Return the latest time to collision[s]."""

        return self.ttc_s

    def draw(self, axes: Any, elems: list[Any]) -> None:
        """
        Draw the Pure Pursuit target and TTC above the plot.

        axes: Matplotlib axes object
        elems: List of plot objects to remove before the next frame
        """

        self.pure_pursuit.draw(axes, elems)
        ttc_text = "infinite" if isinf(self.ttc_s) else f"{self.ttc_s:.2f} s"
        elems.append(
            axes.text(
                0.02,
                1.02,
                f"TTC: {ttc_text}",
                transform=axes.transAxes,
                fontsize=12,
                va="bottom",
            )
        )
