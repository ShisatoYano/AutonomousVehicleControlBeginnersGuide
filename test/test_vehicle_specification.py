"""
Unit test of VehicleSpecification

Author: Shisato Yano
"""

import pytest
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/vehicle")
from vehicle_specification import VehicleSpecification

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/visualization")
from min_max import MinMax


# test instance
spec = VehicleSpecification()


def test_create_instance():
    assert spec.f_len_m == 2.0
    assert spec.f_edge_m == 2.5

    assert spec.r_len_m == 0.0
    assert spec.r_edge_m == 0.5

    assert spec.tread_m == 0.75
    assert spec.width_m == 0.75
    assert spec.wheel_base_m == 2.0

    assert spec.tire_r_m == 0.3
    assert spec.tire_w_m == 0.12
    assert spec.axle_half_m == 0.5
    
    assert spec.color == 'k'
    assert spec.line_w == 1.0
    assert spec.line_type == '-'
    assert spec.area_size_m == 10.0

    assert spec.x_lim.min_value() == -30
    assert spec.x_lim.max_value() == 30
    assert spec.y_lim.min_value() == -30
    assert spec.y_lim.max_value() == 30

    assert spec.max_accel_mps2 == 3.0


def test_overhangs_set_body_edges():
    custom = VehicleSpecification(f_len_m=1.5, r_len_m=1.0,
                                  f_overhang_m=0.8, r_overhang_m=0.3)

    assert custom.f_edge_m == pytest.approx(2.3)
    assert custom.r_edge_m == pytest.approx(1.3)


def test_tread_and_width_scale_with_wheel_base():
    custom = VehicleSpecification(f_len_m=2.5, r_len_m=1.5)

    assert custom.wheel_base_m == 4.0
    assert custom.tread_m == pytest.approx(0.25 * (1.0 + 4.0))
    assert custom.width_m == custom.tread_m


def test_default_limits_are_not_shared_between_instances():
    first = VehicleSpecification()
    second = VehicleSpecification()

    assert first.x_lim is not second.x_lim
    assert first.y_lim is not second.y_lim

    first.x_lim.min = -100
    assert second.x_lim.min_value() == -30


def test_given_limits_are_used():
    x_lim, y_lim = MinMax(-5, 50), MinMax(-10, 20)
    custom = VehicleSpecification(x_lim=x_lim, y_lim=y_lim)

    assert custom.x_lim is x_lim
    assert custom.y_lim is y_lim
