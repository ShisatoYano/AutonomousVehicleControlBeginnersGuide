"""
Unit test of the look-ahead distance of AdaptivePurePursuitController
"""

import pytest
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/control/pure_pursuit")
from adaptive_pure_pursuit_controller import AdaptivePurePursuitController


class FakeState:
    def __init__(self, speed_mps):
        self.speed_mps = speed_mps

    def get_speed_mps(self):
        return self.speed_mps


class FakeCourse:
    def __init__(self, curvature):
        self.curvature = curvature

    def search_nearest_point_index(self, state):
        return 0

    def point_curvature(self, index):
        return self.curvature


def make_controller(curvature, **kwargs):
    spec = SimpleNamespace(wheel_base_m=2.0)
    return AdaptivePurePursuitController(spec, course=FakeCourse(curvature), **kwargs)


def look_ahead(controller, speed_mps):
    controller._calculate_look_ahead_distance(FakeState(speed_mps))
    return controller.look_ahead_distance_m


def test_straight_course_look_ahead_is_gain_times_speed_plus_min():
    ctrl = make_controller(0.0, min_look_ahead_m=2.0, look_forward_gain=0.3, max_look_ahead_m=15.0)
    assert look_ahead(ctrl, 10.0) == pytest.approx(0.3 * 10.0 + 2.0)


def test_high_speed_look_ahead_is_capped_at_max():
    ctrl = make_controller(0.0, min_look_ahead_m=2.0, look_forward_gain=0.3, max_look_ahead_m=15.0)
    assert look_ahead(ctrl, 1000.0) == pytest.approx(15.0)


def test_zero_speed_look_ahead_is_min():
    ctrl = make_controller(0.0, min_look_ahead_m=2.0, look_forward_gain=0.3, max_look_ahead_m=15.0)
    assert look_ahead(ctrl, 0.0) == pytest.approx(2.0)


def test_larger_curvature_gives_shorter_look_ahead_at_same_speed():
    gentle = make_controller(0.1, min_look_ahead_m=2.0, look_forward_gain=0.3, curvature_adapt_gain=1.0)
    sharp = make_controller(0.5, min_look_ahead_m=2.0, look_forward_gain=0.3, curvature_adapt_gain=1.0)
    # (0.3 * 10 + 2) / (1 + 0.1) and (0.3 * 10 + 2) / (1 + 0.5)
    assert look_ahead(gentle, 10.0) == pytest.approx(5.0 / 1.1)
    assert look_ahead(sharp, 10.0) == pytest.approx(5.0 / 1.5)
    assert look_ahead(sharp, 10.0) < look_ahead(gentle, 10.0)


def test_very_large_curvature_never_goes_below_min():
    ctrl = make_controller(100.0, min_look_ahead_m=2.0, look_forward_gain=0.3, curvature_adapt_gain=1.0)
    assert look_ahead(ctrl, 10.0) == pytest.approx(2.0)


def test_negative_curvature_is_treated_like_positive():
    pos = make_controller(0.5)
    neg = make_controller(-0.5)
    assert look_ahead(neg, 10.0) == pytest.approx(look_ahead(pos, 10.0))
