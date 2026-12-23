"""
cv_ctrv_motion_prediction.py

Title: CV vs CTRV Motion Prediction
Description: Compares constant velocity and constant turn rate predictions for moving obstacles
Author: Lenin Mookiah
"""

# import path setting
from pathlib import Path
import sys
from typing import Any

import numpy as np
import numpy.typing as npt
from matplotlib.lines import Line2D

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "prediction")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "visualization")


# import component modules
from global_xy_visualizer import GlobalXYVisualizer
from min_max import MinMax
from motion_prediction import predict_ctrv, predict_cv
from obstacle import Obstacle
from state import State
from time_parameters import TimeParameters


PREDICTION_HORIZON_S = 3.0
SIMULATION_STEP_S = 0.1
STOP_TURN_TARGET_YAW_RAD = np.pi / 2.0
# Accounts for floating-point sums of yaw_rate * dt.
YAW_TOLERANCE_RAD = 1.0e-9
ERROR_START_TIME_S = 3.5
ERROR_HORIZONS_S = (1.0, 2.0, 3.0)
OBSTACLE_NAMES = ("Straight", "Constant turn", "Stops turning")
OBSTACLE_COLORS = ("tab:blue", "tab:orange", "tab:green")
STOP_TURNING_OBSTACLE_INDEX = OBSTACLE_NAMES.index("Stops turning")

# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True


def create_obstacles() -> list[Obstacle]:
    """Create the straight, turning, and stop-turning obstacles."""

    return [
        Obstacle(
            State(
                x_m=-25.0,
                y_m=22.0,
                yaw_rad=0.0,
                speed_mps=3.0,
                color=OBSTACLE_COLORS[0],
            ),
            width_m=1.0,
        ),
        Obstacle(
            State(
                x_m=-18.0,
                y_m=-14.0,
                yaw_rad=0.0,
                speed_mps=3.0,
                color=OBSTACLE_COLORS[1],
            ),
            yaw_rate_rps=0.45,
            width_m=1.0,
        ),
        Obstacle(
            State(
                x_m=10.0,
                y_m=-16.0,
                yaw_rad=0.0,
                speed_mps=3.0,
                color=OBSTACLE_COLORS[2],
            ),
            yaw_rate_rps=np.pi / 8.0,
            width_m=1.0,
        ),
    ]


class MotionPredictionScene:
    """Draw three obstacles and predictions made from their true states."""

    def __init__(self, obstacles: list[Obstacle]) -> None:
        """Initialize with a list of moving ``Obstacle`` objects."""

        self.obstacles = obstacles
        self.names = OBSTACLE_NAMES
        self.colors = OBSTACLE_COLORS

    def update(self, time_s: float) -> None:
        """Advance every obstacle by ``time_s`` seconds."""

        for obstacle in self.obstacles:
            obstacle.update(time_s)

        # Stop the left turn at its target heading. Using yaw rather than an
        # elapsed-time counter keeps the rule correct when frame 0 is rendered
        # twice by the animation machinery.
        stop_turning_obstacle = self.obstacles[STOP_TURNING_OBSTACLE_INDEX]
        if (
            stop_turning_obstacle.state.get_yaw_rad()
            >= STOP_TURN_TARGET_YAW_RAD - YAW_TOLERANCE_RAD
        ):
            stop_turning_obstacle.yaw_rate_rps = 0.0

    def draw(self, axes: Any, elems: list[Any]) -> None:
        """Draw obstacles and their 3-second CV and CTRV predictions."""

        for name, color, obstacle in zip(self.names, self.colors, self.obstacles):
            obstacle.draw(axes, elems)
            state = obstacle.state
            x_m = state.get_x_m()
            y_m = state.get_y_m()
            yaw_rad = state.get_yaw_rad()
            speed_mps = state.get_speed_mps()
            cv_x_m, cv_y_m = predict_cv(
                x_m,
                y_m,
                yaw_rad,
                speed_mps,
                PREDICTION_HORIZON_S,
                SIMULATION_STEP_S,
            )
            ctrv_x_m, ctrv_y_m = predict_ctrv(
                x_m,
                y_m,
                yaw_rad,
                speed_mps,
                obstacle.yaw_rate_rps,
                PREDICTION_HORIZON_S,
                SIMULATION_STEP_S,
            )

            true_path, = axes.plot(
                state.x_history,
                state.y_history,
                color=color,
                linewidth=1.0,
                alpha=0.35,
            )
            path_start_x_m = np.array([x_m])
            path_start_y_m = np.array([y_m])
            cv_line, = axes.plot(
                np.concatenate((path_start_x_m, cv_x_m)),
                np.concatenate((path_start_y_m, cv_y_m)),
                color=color,
                linestyle="--",
                zorder=3,
            )
            ctrv_line, = axes.plot(
                np.concatenate((path_start_x_m, ctrv_x_m)),
                np.concatenate((path_start_y_m, ctrv_y_m)),
                color=color,
                linestyle="-",
                linewidth=3,
                alpha=0.4,
                zorder=2,
            )
            name_label = axes.text(
                x_m,
                y_m + 3.0,
                name,
                color=color,
                fontsize=8,
                ha="center",
            )
            elems.extend((true_path, cv_line, ctrv_line, name_label))

        legend_handles = (
            Line2D([0], [0], color="0.35", linestyle="--", label="CV"),
            Line2D(
                [0],
                [0],
                color="0.35",
                linestyle="-",
                linewidth=3,
                alpha=0.4,
                label="CTRV",
            ),
            Line2D([0], [0], color="0.35", alpha=0.5, label="True path"),
        )
        legend = axes.legend(handles=legend_handles, loc="upper right", fontsize=8)
        elems.append(legend)


def compute_prediction_errors() -> dict[str, dict[str, dict[float, float]]]:
    """Return position errors in meters for predictions made at 3.5 seconds.

    The nested result is indexed by obstacle name, model name, and prediction
    horizon in seconds. The true path uses State's discrete 0.1-second step,
    which holds heading constant during each step. CTRV therefore has a small
    step-size error even for the constant-turn obstacle. The stop-turning
    obstacle reaches its target yaw at about 4 seconds, inside this prediction
    horizon.
    """

    scene = MotionPredictionScene(create_obstacles())
    for _ in range(round(ERROR_START_TIME_S / SIMULATION_STEP_S)):
        scene.update(SIMULATION_STEP_S)

    predictions: dict[
        str,
        dict[
            str,
            tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]],
        ],
    ] = {}
    for name, obstacle in zip(scene.names, scene.obstacles):
        state = obstacle.state
        predictions[name] = {
            "CV": predict_cv(
                state.get_x_m(),
                state.get_y_m(),
                state.get_yaw_rad(),
                state.get_speed_mps(),
                PREDICTION_HORIZON_S,
                SIMULATION_STEP_S,
            ),
            "CTRV": predict_ctrv(
                state.get_x_m(),
                state.get_y_m(),
                state.get_yaw_rad(),
                state.get_speed_mps(),
                obstacle.yaw_rate_rps,
                PREDICTION_HORIZON_S,
                SIMULATION_STEP_S,
            ),
        }

    errors: dict[str, dict[str, dict[float, float]]] = {
        name: {"CV": {}, "CTRV": {}} for name in scene.names
    }
    horizon_steps = {
        round(horizon_s / SIMULATION_STEP_S): horizon_s
        for horizon_s in ERROR_HORIZONS_S
    }
    for future_step in range(1, round(PREDICTION_HORIZON_S / SIMULATION_STEP_S) + 1):
        scene.update(SIMULATION_STEP_S)
        if future_step not in horizon_steps:
            continue

        horizon_s = horizon_steps[future_step]
        prediction_index = future_step - 1
        for name, obstacle in zip(scene.names, scene.obstacles):
            for model_name in ("CV", "CTRV"):
                predicted_x_m, predicted_y_m = predictions[name][model_name]
                errors[name][model_name][horizon_s] = float(
                    np.hypot(
                        predicted_x_m[prediction_index]
                        - obstacle.state.get_x_m(),
                        predicted_y_m[prediction_index]
                        - obstacle.state.get_y_m(),
                    )
                )

    return errors


def main() -> tuple[list[Obstacle], dict[str, dict[str, dict[float, float]]]]:
    """Run the motion prediction animation and return its obstacles and errors."""

    x_lim, y_lim = MinMax(-30, 30), MinMax(-20, 30)
    gif_path = str(Path(__file__).absolute().with_suffix(".gif"))
    time_parameters = TimeParameters(span_sec=8.0, interval_sec=SIMULATION_STEP_S)
    visualizer = GlobalXYVisualizer(
        x_lim,
        y_lim,
        time_parameters,
        show_zoom=False,
        gif_name=gif_path,
    )

    scene = MotionPredictionScene(create_obstacles())
    visualizer.add_object(scene)

    if not show_plot:
        visualizer.not_show_plot()

    visualizer.draw()
    return scene.obstacles, compute_prediction_errors()


if __name__ == "__main__":
    _, prediction_errors = main()
    print("\nPrediction errors from t0 = 3.5 s (m)")
    print(f"{'Obstacle':<15} {'Model':<5} {'1 s':>8} {'2 s':>8} {'3 s':>8}")
    for obstacle_name in OBSTACLE_NAMES:
        for model in ("CV", "CTRV"):
            model_errors = prediction_errors[obstacle_name][model]
            print(
                f"{obstacle_name:<15} {model:<5}"
                f" {model_errors[1.0]:8.4f}"
                f" {model_errors[2.0]:8.4f}"
                f" {model_errors[3.0]:8.4f}"
            )
