"""
Unit tests of the TTC automatic emergency braking controller

Author: Lenin Mookiah
"""

from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/control/aeb"
)
sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar"
)
sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/state"
)
sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/vehicle"
)

from aeb_controller import AebController
from scan_point import ScanPoint
from state import State
from vehicle_specification import VehicleSpecification


class StraightCourse:
    """Small deterministic course stub for controller unit tests."""

    def search_nearest_point_index(self, state: State) -> int:
        return 0

    def calculate_distance_from_point(self, state: State, point_index: int) -> float:
        return 10.0

    def length(self) -> int:
        return 1

    def point_speed_mps(self, point_index: int) -> float:
        return 5.0

    def calculate_angle_difference_rad(
        self, state: State, point_index: int
    ) -> float:
        return 0.0

    def point_x_m(self, point_index: int) -> float:
        return 10.0

    def point_y_m(self, point_index: int) -> float:
        return 0.0


class StubSensors:
    """Sensors stub that returns a chosen LiDAR point cloud."""

    def __init__(
        self,
        points: list[ScanPoint],
        sensor_lon_m: float,
        sensor_lat_m: float = 0.0,
        sensor_yaw_rad: float = 0.0,
    ) -> None:
        self.points = points
        self.lidar = SimpleNamespace(
            params=SimpleNamespace(
                INST_LON_M=sensor_lon_m,
                INST_LAT_M=sensor_lat_m,
                INST_YAW_RAD=sensor_yaw_rad,
            )
        )

    def get_point_cloud_from_lidar(self) -> list[ScanPoint]:
        return self.points


def scan_point(x_m: float, y_m: float) -> ScanPoint:
    """Return a ScanPoint at deterministic sensor-frame coordinates[m]."""

    return ScanPoint(np.hypot(x_m, y_m), np.arctan2(y_m, x_m), x_m, y_m)


def make_controller(
    points: list[ScanPoint], sensor_lat_m: float = 0.0
) -> AebController:
    """Return an AEB controller with fixed test parameters."""

    spec = VehicleSpecification()
    sensors = StubSensors(
        points, sensor_lon_m=1.0, sensor_lat_m=sensor_lat_m
    )
    return AebController(
        spec,
        StraightCourse(),
        sensors,
        ttc_threshold_s=2.0,
        brake_decel_mps2=4.0,
    )


def test_brakes_when_obstacle_point_is_close_ahead() -> None:
    # The sensor is at vehicle x=1.0 m, so its x=6.5 m point is at vehicle
    # x=7.5 m. The front edge is x=2.5 m, giving a 5.0 m gap and a TTC of
    # 5.0 / 5.0 = 1.0 s by hand.
    controller = make_controller([scan_point(6.5, 0.0)])

    controller.update(State(speed_mps=5.0), time_s=0.1)

    assert controller.get_ttc_s() == 1.0
    assert controller.get_target_accel_mps2() == -4.0


def test_does_not_brake_when_same_obstacle_is_beside_lane() -> None:
    # Default width_m is the 0.75 m body half-width. With the 0.5 m margin,
    # the corridor is -1.25 m to +1.25 m, so vehicle y=2.0 m is outside.
    controller = make_controller([scan_point(6.5, 2.0)])

    controller.update(State(speed_mps=5.0), time_s=0.1)

    assert np.isinf(controller.get_ttc_s())
    # Course target and current speed are both 5 m/s, so normal acceleration
    # is 1.0 * (5.0 - 5.0) = 0.0 m/s2.
    assert controller.get_target_accel_mps2() == 0.0


def test_brakes_for_obstacle_point_inside_lane_margin() -> None:
    # Vehicle y=1.0 m is outside the 0.75 m body half-width but inside the
    # 1.25 m half-width after adding the 0.5 m lane margin.
    controller = make_controller([scan_point(6.5, 1.0)])

    controller.update(State(speed_mps=5.0), time_s=0.1)

    assert controller.get_ttc_s() == 1.0
    assert controller.get_target_accel_mps2() == -4.0


def test_transforms_laterally_offset_sensor_point_to_vehicle_frame() -> None:
    # A sensor mounted at vehicle y=0.5 m sees a vehicle-centred obstacle at
    # sensor y=-0.5 m. Transforming it gives vehicle y=0.0 m and vehicle
    # x=7.5 m, hence the same hand-computed 5.0 m gap and 1.0 s TTC.
    controller = make_controller(
        [scan_point(6.5, -0.5)], sensor_lat_m=0.5
    )

    controller.update(State(speed_mps=5.0), time_s=0.1)

    assert controller.get_ttc_s() == 1.0
    assert controller.get_target_accel_mps2() == -4.0


def test_rejects_nonpositive_ttc_threshold() -> None:
    with pytest.raises(ValueError, match="ttc_threshold_s must be positive"):
        AebController(
            VehicleSpecification(),
            StraightCourse(),
            StubSensors([], sensor_lon_m=1.0),
            ttc_threshold_s=0.0,
            brake_decel_mps2=4.0,
        )


def test_rejects_nonpositive_brake_deceleration() -> None:
    with pytest.raises(ValueError, match="brake_decel_mps2 must be positive"):
        AebController(
            VehicleSpecification(),
            StraightCourse(),
            StubSensors([], sensor_lon_m=1.0),
            ttc_threshold_s=2.0,
            brake_decel_mps2=0.0,
        )


def test_ttc_is_infinite_at_zero_speed() -> None:
    controller = make_controller([scan_point(6.5, 0.0)])

    controller.update(State(speed_mps=0.0), time_s=0.1)

    assert np.isinf(controller.get_ttc_s())


def test_acceleration_is_zero_once_latched_braking_stops_vehicle() -> None:
    controller = make_controller([scan_point(6.5, 0.0)])
    controller.update(State(speed_mps=5.0), time_s=0.1)

    controller.update(State(speed_mps=0.0), time_s=0.1)

    assert controller.get_target_accel_mps2() == 0.0


def test_latched_braking_clamps_final_step_to_zero_speed() -> None:
    controller = make_controller([])
    controller.braking = True
    state = State(speed_mps=0.2)

    controller.update(state, time_s=0.1)

    # By hand, -0.2 m/s / 0.1 s = -2.0 m/s2, which changes speed by
    # -2.0 * 0.1 = -0.2 m/s and therefore lands exactly on zero.
    assert controller.get_target_accel_mps2() == -2.0
    state.update(controller.get_target_accel_mps2(), 0.0, 0.1)
    assert state.get_speed_mps() == 0.0


def test_latched_braking_uses_full_deceleration_at_zero_time_step() -> None:
    controller = make_controller([])
    controller.braking = True

    controller.update(State(speed_mps=0.2), time_s=0.0)

    # With no elapsed time, the final-step ratio is undefined, so the expected
    # command is the configured braking magnitude: -4.0 m/s2 by hand.
    assert controller.get_target_accel_mps2() == -4.0


def test_ignores_point_between_sensor_and_vehicle_front_edge() -> None:
    # The sensor is at vehicle x=1.0 m, so its x=1.0 m point is at vehicle
    # x=2.0 m. That is behind the front edge at x=2.5 m and cannot form a gap.
    controller = make_controller([scan_point(1.0, 0.0)])

    controller.update(State(speed_mps=5.0), time_s=0.1)

    assert np.isinf(controller.get_ttc_s())
    # Course target and current speed are both 5 m/s, so normal acceleration
    # is 1.0 * (5.0 - 5.0) = 0.0 m/s2 by hand.
    assert controller.get_target_accel_mps2() == 0.0
