"""
test_contact_check.py

Test that the contact check in conftest.py detects a vehicle touching an obstacle

Author: Shisato Yano
"""

from pathlib import Path
import sys

import numpy as np
import numpy.typing as npt
import pytest

from conftest import rectangles_overlap

components_dir = str(Path(__file__).absolute().parent) + "/../src/components"
sys.path.append(components_dir + "/obstacle")
sys.path.append(components_dir + "/state")
sys.path.append(components_dir + "/vehicle")
sys.path.append(components_dir + "/visualization")
from four_wheels_vehicle import FourWheelsVehicle
from global_xy_visualizer import GlobalXYVisualizer
from min_max import MinMax
from obstacle import Obstacle
from state import State
from time_parameters import TimeParameters
from vehicle_specification import VehicleSpecification


def square(center_x_m: float, half_side_m: float) -> npt.NDArray[np.float64]:
    """Closed outline of a square on the x axis, as a 5 x 2 array of x and y[m]"""
    return np.array([[1, 1], [-1, 1], [-1, -1], [1, -1], [1, 1]]) * half_side_m + [center_x_m, 0.0]


@pytest.mark.parametrize("other, expected", [
    pytest.param(square(1.5, 1.0), True, id="overlapping"),
    pytest.param(square(3.0, 1.0), False, id="apart"),
    pytest.param(square(0.0, 0.2), True, id="contained"),
])
def test_rectangles_overlap(other: npt.NDArray[np.float64], expected: bool) -> None:
    assert rectangles_overlap(square(0.0, 1.0), other) == expected
    assert rectangles_overlap(other, square(0.0, 1.0)) == expected


def test_contact_in_drawn_frame_fails_the_test() -> None:
    x_lim, y_lim = MinMax(-5, 5), MinMax(-5, 5)
    visualizer = GlobalXYVisualizer(x_lim, y_lim, TimeParameters(span_sec=1))
    visualizer.add_object(Obstacle(State(x_m=3.0), length_m=1.0, width_m=1.0))
    visualizer.add_object(FourWheelsVehicle(State(), VehicleSpecification()))
    visualizer.not_show_plot()

    with pytest.raises(pytest.fail.Exception, match="touched an obstacle at frame 0"):
        visualizer.draw()
