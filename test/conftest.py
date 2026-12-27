"""
conftest.py

Test configuration for deterministic test runs

Selects a non-interactive matplotlib backend and reseeds the random number
generator for each test, so repeated test runs give the same results on any
machine and no component's global state leaks between tests.

Also fails any test in which the vehicle's body touches an obstacle in a frame
drawn by GlobalXYVisualizer.

Author: Goldloli
GitHub: https://github.com/Goldloli
"""

from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")

from matplotlib.axes import Axes
from matplotlib.path import Path as OutlinePath
import numpy as np
import numpy.typing as npt
import pytest

components_dir = str(Path(__file__).absolute().parent) + "/../src/components"
sys.path.append(components_dir + "/obstacle")
sys.path.append(components_dir + "/vehicle")
sys.path.append(components_dir + "/visualization")
from four_wheels_vehicle import FourWheelsVehicle
from global_xy_visualizer import GlobalXYVisualizer
from obstacle import Obstacle

# Rewrite the shared checks' asserts, so a failure shows the measured values
pytest.register_assert_rewrite("path_tracking_checks", "path_planning_checks", "mapping_checks")


@pytest.fixture(autouse=True)
def reseed_random_numbers_for_each_test():
    np.random.seed(42)
    yield


def rectangles_overlap(corners_a_m: npt.NDArray[np.float64],
                       corners_b_m: npt.NDArray[np.float64]) -> bool:
    """
    Returns True if two rectangles cross each other or one contains the other

    corners_a_m, corners_b_m: n x 2 arrays of x and y coordinates[m] of a closed outline
    """
    return bool(OutlinePath(corners_a_m).intersects_path(OutlinePath(corners_b_m), filled=True))


@pytest.fixture(autouse=True)
def fail_when_vehicle_touches_obstacle(monkeypatch: pytest.MonkeyPatch) -> None:
    # (x[m], y[m], outline) of everything drawn in the current frame
    vehicles = []
    obstacles = []
    original_vehicle_draw = FourWheelsVehicle.draw
    original_obstacle_draw = Obstacle.draw
    original_update = GlobalXYVisualizer.update

    def recorded_vehicle_draw(vehicle: FourWheelsVehicle, axes: Axes, elems: list) -> None:
        outline = vehicle.body.transformed_outline(vehicle.state.x_y_yaw(), 0.0).T
        vehicles.append((vehicle.state.get_x_m(), vehicle.state.get_y_m(), outline))
        original_vehicle_draw(vehicle, axes, elems)

    def recorded_obstacle_draw(obstacle: Obstacle, axes: Axes, elems: list) -> None:
        outline = np.column_stack(obstacle.vertex_xy())
        obstacles.append((obstacle.state.get_x_m(), obstacle.state.get_y_m(), outline))
        original_obstacle_draw(obstacle, axes, elems)

    def checked_update(visualizer: GlobalXYVisualizer, i: int, elems: list, axes: Axes) -> None:
        vehicles.clear()
        obstacles.clear()
        original_update(visualizer, i, elems, axes)
        for vehicle_x_m, vehicle_y_m, vehicle_outline in vehicles:
            for obstacle_x_m, obstacle_y_m, obstacle_outline in obstacles:
                if rectangles_overlap(vehicle_outline, obstacle_outline):
                    pytest.fail(
                        f"The vehicle touched an obstacle at frame {i} "
                        f"(Time = {visualizer.time_params.current_sec(i):.2f}[s]): "
                        f"vehicle at ({vehicle_x_m:.2f}, {vehicle_y_m:.2f}), "
                        f"obstacle at ({obstacle_x_m:.2f}, {obstacle_y_m:.2f})")

    monkeypatch.setattr(FourWheelsVehicle, "draw", recorded_vehicle_draw)
    monkeypatch.setattr(Obstacle, "draw", recorded_obstacle_draw)
    monkeypatch.setattr(GlobalXYVisualizer, "update", checked_update)
