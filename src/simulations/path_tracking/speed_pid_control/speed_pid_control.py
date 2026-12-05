"""
speed_pid_control.py

Title: Speed Control with PID and Feedforward
Description: Compares P, PI, PID, and feedforward speed control on an uphill road
Author: Lenin Mookiah
"""

from dataclasses import dataclass
from math import exp, sin
from pathlib import Path
import sys

import matplotlib.pyplot as plt


abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "control/speed_pid")
sys.path.append(abs_dir_path + relative_path + "common")
sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "vehicle")
sys.path.append(abs_dir_path + relative_path + "visualization")

from four_wheels_vehicle import FourWheelsVehicle
from global_xy_visualizer import GlobalXYVisualizer
from min_max import MinMax
from save_gif import is_save_gif_enabled
from speed_pid_controller import GRAVITY_MPS2, SpeedPidController
from state import State
from time_parameters import TimeParameters
from vehicle_specification import VehicleSpecification


show_plot = True

TIME_STEP_S = 0.1
SIMULATION_SPAN_S = 28.0
SLOPE_START_S = 8.0
SLOPE_END_S = 16.0
SLOPE_RAD = 0.08
STEP_UP_S = 2.0
STEP_DOWN_S = 18.0
INITIAL_SPEED_MPS = 5.0
HIGH_SPEED_MPS = 7.0
FINAL_SPEED_MPS = 6.0
DEFAULT_TAU_S = 0.5
KP = 1.0
KI = 0.29
KD = 0.02
LANE_POSITIONS_M = (-21.0, -7.0, 7.0, 21.0)
Y_LIMIT_M = MinMax(-33.0, 31.0)


@dataclass
class ControllerResult:
    """Recorded values and summary measurements for one controller.

    time_s: Sample times[s], shape (number of simulation steps,)
    speed_mps: Vehicle speeds[m/s], shape (number of simulation steps,)
    error_mps: Target minus measured speed[m/s], same shape as time_s
    slope_steady_error_mps: Absolute error at the end of the slope[m/s], or
                            None when the run was stopped early
    step_overshoot_mps: Maximum speed above the high-speed target[m/s], or None
                        when the run was stopped early
    slope_transient_error_mps: Peak absolute error in the first two slope
                               seconds[m/s], or None when stopped early
    max_command_mps2: Maximum absolute acceleration command[m/s2], or None
                      when the run was stopped early
    """

    time_s: list[float]
    speed_mps: list[float]
    error_mps: list[float]
    slope_steady_error_mps: float | None
    step_overshoot_mps: float | None
    slope_transient_error_mps: float | None
    max_command_mps2: float | None


class FirstOrderDrivetrainPlant:
    """Apply drivetrain lag and uphill resistance to an acceleration command.

    The vehicle model and command interface will change in #108, so this
    teaching plant stays in the simulation instead of being added to State.
    The lag equation is ``da_act/dt = (a_cmd - a_act) / tau_s``. Its exact
    constant-input step is used here, which is stable for every positive time
    step. The acceleration passed to the vehicle is
    ``a_act - GRAVITY_MPS2 * sin(slope_rad)``.

    Sign convention: a positive slope is uphill; positive acceleration is
    forward.
    """

    def __init__(self, tau_s: float) -> None:
        """Initialize the plant.

        tau_s: Drivetrain time constant[s], which must be positive
        """

        if tau_s <= 0.0:
            raise ValueError("tau_s must be positive")
        self.tau_s = tau_s
        self.actual_accel_mps2 = 0.0

    def update(
        self, commanded_accel_mps2: float, slope_rad: float, time_s: float
    ) -> float:
        """Return the acceleration passed to the vehicle[m/s2].

        commanded_accel_mps2: Bounded forward acceleration command[m/s2]
        slope_rad: Road slope angle[rad], positive uphill
        time_s: Simulation time step[s], which must be positive
        """

        if time_s <= 0.0:
            raise ValueError("time_s must be positive")
        response_fraction = 1.0 - exp(-time_s / self.tau_s)
        self.actual_accel_mps2 += (
            commanded_accel_mps2 - self.actual_accel_mps2
        ) * response_fraction
        return self.actual_accel_mps2 - GRAVITY_MPS2 * sin(slope_rad)


class SpeedControlRunner:
    """Adapt a speed controller and teaching plant to FourWheelsVehicle.

    The acceleration clamp is a safety limit. The demonstration gains and
    references are chosen so none of the four controllers reaches it.
    """

    def __init__(
        self,
        name: str,
        controller: SpeedPidController,
        tau_s: float,
        max_accel_mps2: float,
        lane_y_m: float,
        label_color: str,
    ) -> None:
        """Initialize one simulation run.

        name: Label drawn beside the vehicle
        controller: Longitudinal speed controller
        tau_s: Drivetrain time constant[s]
        max_accel_mps2: Symmetric command limit[m/s2]
        lane_y_m: Vehicle lane center y-coordinate[m]
        label_color: Matplotlib color string for the controller label
        """

        self.name = name
        self.controller = controller
        self.plant = FirstOrderDrivetrainPlant(tau_s)
        self.max_accel_mps2 = max_accel_mps2
        self.step_index = 0
        self._target_accel_mps2 = 0.0
        self._lane_y_m = lane_y_m
        self._label_color = label_color
        self.time_history_s: list[float] = []
        self.speed_history_mps: list[float] = []
        self.error_history_mps: list[float] = []
        self.command_history_mps2: list[float] = []

    def update(self, state: State, time_s: float) -> None:
        """Update the command returned through the vehicle controller API.

        state: Current vehicle state
        time_s: Simulation time step[s]
        """

        final_step_index = round(SIMULATION_SPAN_S / TIME_STEP_S)
        if self.step_index > final_step_index:
            return

        # FuncAnimation can draw frame 0 twice when it has no init_func. Use
        # this runner's integer step so events never depend on frame callbacks
        # or on accumulated floating-point additions.
        elapsed_s = self.step_index * TIME_STEP_S
        target_speed_mps = target_speed_at_time_mps(elapsed_s)
        # A discontinuous setpoint has no finite reference acceleration.
        target_accel_mps2 = 0.0
        slope_rad = slope_at_time_rad(elapsed_s)
        commanded_accel_mps2 = self.controller.update(
            target_speed_mps,
            target_accel_mps2,
            state.get_speed_mps(),
            slope_rad,
            time_s,
        )
        # Keep the demo within VehicleSpecification's acceleration capability.
        commanded_accel_mps2 = max(
            -self.max_accel_mps2,
            min(self.max_accel_mps2, commanded_accel_mps2),
        )

        self.time_history_s.append(elapsed_s)
        self.speed_history_mps.append(state.get_speed_mps())
        self.error_history_mps.append(target_speed_mps - state.get_speed_mps())
        self.command_history_mps2.append(commanded_accel_mps2)

        self._target_accel_mps2 = self.plant.update(
            commanded_accel_mps2, slope_rad, time_s
        )
        self.step_index += 1

    def get_target_accel_mps2(self) -> float:
        """Return the plant output acceleration[m/s2]."""

        return self._target_accel_mps2

    def get_target_yaw_rate_rps(self) -> float:
        """Return zero yaw rate[rad/s] for the straight road."""

        return 0.0

    def get_target_steer_rad(self) -> float:
        """Return zero steering angle[rad] for the straight road."""

        return 0.0

    def draw(self, axes: plt.Axes, elems: list[object]) -> None:
        """Draw the controller name beside its vehicle.

        axes: Animation plot axes
        elems: Artists removed before the next animation frame
        """

        label = axes.text(
            1.0,
            self._lane_y_m - 6.0,
            self.name,
            fontsize=10,
            color=self._label_color,
        )
        elems.append(label)

class StraightRoad:
    """Draw four parallel lanes and mark the interval with uphill resistance."""

    def draw(self, axes: plt.Axes, elems: list[object]) -> None:
        """Draw the flat road.

        axes: Animation plot axes
        elems: Artists removed before the next animation frame
        """

        for lane_y_m in LANE_POSITIONS_M:
            slope_segment, = axes.plot(
                [60.0, 145.0],
                [lane_y_m, lane_y_m],
                color="0.9",
                linewidth=6,
                zorder=0,
            )
            line, = axes.plot([0.0, 180.0], [lane_y_m, lane_y_m], "--", color="0.75")
            elems.append(slope_segment)
            elems.append(line)
        slope_label = axes.text(
            102.5,
            -30.0,
            "Uphill resistance (flat drawing)",
            ha="center",
            fontsize=10,
        )
        elems.append(slope_label)


class SpeedLabelLayout:
    """Keep State's automatic speed labels readable near the right edge."""

    def draw(self, axes: plt.Axes, elems: list[object]) -> None:
        """Right-align speed labels after their vehicles pass 140 m.

        axes: Animation plot axes
        elems: Artists removed before the next animation frame
        """

        for label in axes.texts:
            if (
                label.get_text().startswith("Speed:")
                and label.get_position()[0] > 140.0
            ):
                label.set_horizontalalignment("right")


def target_speed_at_time_mps(time_s: float) -> float:
    """Return the piecewise-constant target speed[m/s] at time_s[s]."""

    if time_s < STEP_UP_S:
        return INITIAL_SPEED_MPS
    if time_s < STEP_DOWN_S:
        return HIGH_SPEED_MPS
    return FINAL_SPEED_MPS


def slope_at_time_rad(time_s: float) -> float:
    """Return the road slope[rad] at time_s[s]."""

    if SLOPE_START_S <= time_s < SLOPE_END_S:
        return SLOPE_RAD
    return 0.0


def summarize_runner(runner: SpeedControlRunner) -> ControllerResult:
    """Build metrics from one runner's one-dimensional histories.

    runner: Completed controller and plant simulation
    """

    slope_steady_errors_mps = [
        abs(error_mps)
        for time_s, error_mps in zip(
            runner.time_history_s, runner.error_history_mps
        )
        if time_s < SLOPE_END_S
    ]
    slope_transient_errors_mps = [
        abs(error_mps)
        for time_s, error_mps in zip(
            runner.time_history_s, runner.error_history_mps
        )
        if SLOPE_START_S <= time_s < SLOPE_START_S + 2.0
    ]
    step_speeds_mps = [
        speed_mps
        for time_s, speed_mps in zip(
            runner.time_history_s, runner.speed_history_mps
        )
        if STEP_UP_S <= time_s < SLOPE_START_S
    ]

    return ControllerResult(
        time_s=runner.time_history_s,
        speed_mps=runner.speed_history_mps,
        error_mps=runner.error_history_mps,
        slope_steady_error_mps=abs(slope_steady_errors_mps[-1]),
        step_overshoot_mps=max(0.0, max(step_speeds_mps) - HIGH_SPEED_MPS),
        slope_transient_error_mps=max(slope_transient_errors_mps),
        max_command_mps2=max(map(abs, runner.command_history_mps2)),
    )


def partial_result(runner: SpeedControlRunner) -> ControllerResult:
    """Return recorded histories without metrics for an interrupted run.

    runner: Controller and plant simulation stopped before its final sample
    """

    return ControllerResult(
        time_s=runner.time_history_s,
        speed_mps=runner.speed_history_mps,
        error_mps=runner.error_history_mps,
        slope_steady_error_mps=None,
        step_overshoot_mps=None,
        slope_transient_error_mps=None,
        max_command_mps2=None,
    )


def runner_covers_whole_span(runner: SpeedControlRunner) -> bool:
    """Return whether the runner recorded every configured simulation sample."""

    expected_sample_count = round(SIMULATION_SPAN_S / TIME_STEP_S) + 1
    return len(runner.time_history_s) >= expected_sample_count


def plot_results(
    results: dict[str, ControllerResult], save_figure: bool
) -> None:
    """Plot speed and speed error histories.

    results: Results keyed by controller name; each history has shape
             (number of simulation steps,)
    save_figure: Save a PNG when true, otherwise show it when show_plot is true
    """

    figure, (speed_axes, error_axes) = plt.subplots(2, 1, sharex=True, figsize=(9, 7))
    target_times_s = [0.0, STEP_UP_S, STEP_DOWN_S, SIMULATION_SPAN_S]
    target_speeds_mps = [
        INITIAL_SPEED_MPS,
        HIGH_SPEED_MPS,
        FINAL_SPEED_MPS,
        FINAL_SPEED_MPS,
    ]
    speed_axes.step(
        target_times_s,
        target_speeds_mps,
        where="post",
        color="black",
        linestyle="--",
        label="Target",
    )
    for name, result in results.items():
        speed_axes.plot(result.time_s, result.speed_mps, label=name)
        error_axes.plot(result.time_s, result.error_mps, label=name)

    for axes in (speed_axes, error_axes):
        axes.axvspan(SLOPE_START_S, SLOPE_END_S, color="0.9", label="Uphill")
        axes.grid(True)
        axes.legend(loc="best")
    speed_axes.set_ylabel("Speed [m/s]")
    error_axes.set_ylabel("Speed error [m/s]")
    error_axes.set_xlabel("Time [s]")
    figure.tight_layout()

    if save_figure:
        figure.savefig(
            Path(__file__).absolute().parent / "speed_pid_control_results.png",
            dpi=120,
        )
        plt.close(figure)
    elif show_plot:
        plt.show()
    else:
        plt.close(figure)


def reduce_gif_frames(gif_path: Path) -> None:
    """Keep every third GIF frame while preserving the animation duration.

    gif_path: Path of the generated GIF
    """

    from PIL import Image, ImageSequence

    reduced_path = gif_path.with_name(gif_path.stem + "_reduced.gif")
    with Image.open(gif_path) as image:
        frame_stride = 3
        duration_ms = (
            image.info.get("duration", int(TIME_STEP_S * 1000)) * frame_stride
        )
        loop = image.info.get("loop", 0)
        frames = [
            frame.copy()
            for index, frame in enumerate(ImageSequence.Iterator(image))
            if index % frame_stride == 0
        ]
    frames[0].save(
        reduced_path,
        save_all=True,
        append_images=frames[1:],
        duration=duration_ms,
        loop=loop,
        optimize=True,
    )
    reduced_path.replace(gif_path)


def main(tau_s: float = DEFAULT_TAU_S) -> dict[str, ControllerResult]:
    """Run the comparison and return histories, plus metrics when complete.

    tau_s: Drivetrain time constant[s]

    If the animation window is closed early, each result contains the partial
    histories and has None for every summary metric.
    """

    gif_path = Path(__file__).absolute().parent / "speed_pid_control.gif"
    vis = GlobalXYVisualizer(
        MinMax(-5.0, 185.0),
        Y_LIMIT_M,
        TimeParameters(span_sec=SIMULATION_SPAN_S, interval_sec=TIME_STEP_S),
        show_zoom=False,
        gif_name=str(gif_path),
    )
    vis.add_object(StraightRoad())

    configurations = {
        "P": (KP, 0.0, 0.0, False),
        "PI": (KP, KI, 0.0, False),
        # Error changes slowly here, so this small derivative gain has little effect.
        "PID": (KP, KI, KD, False),
        "PID + feedforward": (KP, KI, KD, True),
    }
    colors = ("tab:blue", "tab:orange", "tab:green", "tab:red")
    runners: dict[str, SpeedControlRunner] = {}

    for (name, gains), lane_y_m, color in zip(
        configurations.items(), LANE_POSITIONS_M, colors
    ):
        spec = VehicleSpecification(
            color=color,
            line_type="-",
            x_lim=MinMax(-5.0, 185.0),
            y_lim=Y_LIMIT_M,
        )
        controller = SpeedPidController(*gains)
        runner = SpeedControlRunner(
            name,
            controller,
            tau_s,
            spec.max_accel_mps2,
            lane_y_m,
            color,
        )
        vehicle = FourWheelsVehicle(
            State(y_m=lane_y_m, speed_mps=INITIAL_SPEED_MPS, color=color),
            spec,
            controller=runner,
            show_zoom=False,
        )
        runners[name] = runner
        vis.add_object(vehicle)
    vis.add_object(SpeedLabelLayout())

    if not show_plot:
        vis.not_show_plot()
    vis.draw()

    save_gif = is_save_gif_enabled()
    if not all(runner_covers_whole_span(runner) for runner in runners.values()):
        print("Simulation stopped early; returning partial histories.")
        return {name: partial_result(runner) for name, runner in runners.items()}

    results = {name: summarize_runner(runner) for name, runner in runners.items()}
    if save_gif and show_plot:
        reduce_gif_frames(gif_path)
    plot_results(results, save_figure=save_gif)
    return results


if __name__ == "__main__":
    main()
