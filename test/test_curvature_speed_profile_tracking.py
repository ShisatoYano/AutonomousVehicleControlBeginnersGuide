"""
Test of the simulation comparing a constant target speed with a curvature speed profile

Author: Akshaj V Nair
"""

from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/path_tracking/curvature_speed_profile")
import curvature_speed_profile_tracking


def test_simulation():
    curvature_speed_profile_tracking.show_plot = False

    runs = curvature_speed_profile_tracking.main()

    def max_abs(values: list[float]) -> float:
        return max(abs(value) for value in values)

    constant, profile = runs["constant"], runs["profile"]
    # With a constant speed the curves exceed the limit; the profile keeps the vehicle close to it
    # (the vehicle follows its target speed with a small delay, hence the margin)
    assert max_abs(constant["lat_accel_mps2"]) > 1.5 * curvature_speed_profile_tracking.MAX_LAT_ACCEL_MPS2
    assert max_abs(profile["lat_accel_mps2"]) < 1.25 * curvature_speed_profile_tracking.MAX_LAT_ACCEL_MPS2
    # Both runs reach the end of the course and stop there
    for run in (constant, profile):
        assert run["speed_mps"][-1] == 0.0
        assert run["distance_m"][-1] > 0.9 * runs["limit"]["distance_m"][-1]
