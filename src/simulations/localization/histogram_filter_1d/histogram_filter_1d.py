"""
histogram_filter_1d.py

Title: Histogram Filter 1D
Description: Estimates a 1 dimensional position with a histogram filter, whose belief can have several peaks when the vehicle sees doors that look the same
Author: Bitan Karak
"""

# Histogram filter (discrete Bayes filter) sample program to estimate 1 dimensional position.
#
# A vehicle drives along a line at a velocity, v. The line is split into cells, and the
# filter keeps one probability per cell: the belief. Unlike the Kalman filter, whose belief
# is one Gaussian with one peak, this belief can have any shape.
#
# Scenario 1, doors: a sensor only says "door" or "no door", and all doors look the same.
# After the first door the vehicle could be at any door, so the belief has one peak per
# door. After it drives on and sees another door, only one peak fits both observations.
#
# Scenario 2, comparison: the door sensor is replaced by a noisy position observation, as
# in kalman_filter_1d_pos.py. Both filters then estimate the same thing, and with a fine
# grid the histogram filter's belief matches the Kalman filter's Gaussian.

import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import numpy.typing as npt

# parameters of the line and the grid
WORLD_LENGTH_M = 25.0
CELL_SIZE_M = 0.1

# parameters of the motion
INTERVAL_SEC = 0.1
VELOCITY_MPS = 1.0
VELOCITY_NOISE_STD_MPS = 0.5
START_POSITION_M = 1.0

# parameters of the door sensor
DOOR_POSITIONS_M = [3.0, 7.0, 17.0]
DOOR_WIDTH_M = 1.0
CORRECT_READING_PROBABILITY = 0.8

# moments of scenario 1 to plot: start, after the first door, after moving on, after the second door
SNAPSHOT_TIMES_SEC = [0.0, 2.6, 5.0, 6.6]

# parameters of scenario 2 (comparison with the Kalman filter)
COMPARISON_TIME_LIMIT_SEC = 10.0
POSITION_NOISE_STD_M = 1.0

# flag to switch showing output graph or not
show_plot = True

# saving the figure requires the --save-png option, so a normal run never overwrites it
FIGURE_PATH = Path(__file__).absolute().parent / "histogram_filter_1d.png"


class HistogramFilter1d:
    """
    Class to estimate 1 dimensional position by a histogram filter.
    The belief is a probability per cell; cell i covers [i * cell_size_m, (i + 1) * cell_size_m).
    """

    def __init__(self, world_length_m: float, cell_size_m: float, interval_sec: float,
                 velocity_noise_std_mps: float) -> None:
        """
        Constructor
        world_length_m: length[m] of the line the vehicle drives on
        cell_size_m: size[m] of one cell of the grid
        interval_sec: interval time[s] between two filter steps
        velocity_noise_std_mps: standard deviation[m/s] of the noise in the velocity input
        """

        self.CELL_SIZE_M = cell_size_m
        self.DT = interval_sec
        self.VELOCITY_NOISE_STD_MPS = velocity_noise_std_mps

        num_cells = int(round(world_length_m / cell_size_m))
        # center position[m] of each cell, shape (num_cells,)
        self.cell_centers_m = (np.arange(num_cells) + 0.5) * cell_size_m

        # the vehicle doesn't know where it is: every cell is equally likely
        self.belief = np.full(num_cells, 1.0 / num_cells)

    def motion_kernel(self, velocity_mps: float) -> npt.NDArray[np.float64]:
        """
        Function to make the discrete kernel of one motion step
        The vehicle moves velocity_mps * DT, with Gaussian noise of standard deviation
        VELOCITY_NOISE_STD_MPS * DT. Element k is the probability of moving by
        (k - half_width) cells, so the kernel has an odd length and is centered on index half_width.

        velocity_mps: velocity input[m/s], including noise
        Returns the kernel, shape (2 * half_width + 1,), summing to 1
        """

        shift_m = velocity_mps * self.DT
        motion_std_m = max(self.VELOCITY_NOISE_STD_MPS * self.DT, 1e-6)
        # wide enough to hold the shift and 4 standard deviations around it
        half_width = int(np.ceil((abs(shift_m) + 4.0 * motion_std_m) / self.CELL_SIZE_M)) + 1
        offsets_m = np.arange(-half_width, half_width + 1) * self.CELL_SIZE_M
        kernel = np.exp(-0.5 * ((offsets_m - shift_m) / motion_std_m) ** 2)
        return kernel / np.sum(kernel)

    def predict(self, velocity_mps: float) -> None:
        """
        Function to predict the belief at the next time
        bel_pred(x) = sum over x' of p(x | x', u) * bel(x')
        Shifting by the motion and blurring with its noise is a convolution with the kernel.
        Probability that moves past either end of the line is lost, so the belief is normalized again.

        velocity_mps: velocity input[m/s], including noise
        """

        kernel = self.motion_kernel(velocity_mps)
        half_width = len(kernel) // 2
        # full convolution, then keep the cells of the grid: element i + half_width of the
        # full result belongs to cell i. Unlike mode="same", this stays correct when the
        # kernel is longer than the grid.
        full = np.convolve(self.belief, kernel)
        predicted = full[half_width:half_width + len(self.belief)]
        total = np.sum(predicted)
        if total <= 0.0:
            # every possible position moved off the line: the vehicle is lost
            self.belief = np.full(len(self.belief), 1.0 / len(self.belief))
            return
        self.belief = predicted / total

    def update(self, likelihood: npt.NDArray[np.float64]) -> None:
        """
        Function to update the belief with an observation
        bel(x) = eta * p(z | x) * bel_pred(x), where eta makes the belief sum to 1

        likelihood: p(z | x) for the observation z in each cell, shape (num_cells,)
        """

        posterior = likelihood * self.belief
        total = np.sum(posterior)
        if total <= 0.0:
            # the observation is impossible in every cell the belief allows:
            # keep the prediction instead of dividing by zero
            return
        self.belief = posterior / total

    def door_likelihood(self, door_seen: bool, door_positions_m: list[float],
                        door_width_m: float, correct_probability: float) -> npt.NDArray[np.float64]:
        """
        Function to compute p(z | x) of the door sensor in each cell
        At a door the sensor says "door" with correct_probability; elsewhere it says
        "no door" with correct_probability.

        door_seen: the observation, True for "door"
        door_positions_m: center positions[m] of the doors
        door_width_m: width[m] of one door
        correct_probability: probability[-] that one reading is correct
        Returns the likelihood, shape (num_cells,)
        """

        at_door = is_at_door(self.cell_centers_m, door_positions_m, door_width_m)
        reading_matches = at_door == door_seen
        return np.where(reading_matches, correct_probability, 1.0 - correct_probability)

    def position_likelihood(self, observed_position_m: float,
                            position_noise_std_m: float) -> npt.NDArray[np.float64]:
        """
        Function to compute p(z | x) of a noisy position observation in each cell
        z = x + noise, noise ~ N(0, position_noise_std_m^2)

        observed_position_m: observed position[m]
        position_noise_std_m: standard deviation[m] of the observation noise
        Returns the likelihood, shape (num_cells,)
        """

        if position_noise_std_m <= 0.0:
            raise ValueError("position_noise_std_m must be positive")
        error_m = observed_position_m - self.cell_centers_m
        return np.exp(-0.5 * (error_m / position_noise_std_m) ** 2)

    def density(self) -> npt.NDArray[np.float64]:
        """
        Function to convert the belief into a probability density[1/m], comparable to a Gaussian pdf
        Returns the density, shape (num_cells,)
        """

        return self.belief / self.CELL_SIZE_M


def is_at_door(positions_m: npt.NDArray[np.float64], door_positions_m: list[float],
               door_width_m: float) -> npt.NDArray[np.bool_]:
    """
    Function to check which positions are in front of a door

    positions_m: positions[m] to check, shape (n,)
    door_positions_m: center positions[m] of the doors
    door_width_m: width[m] of one door
    Returns True where a position is within half a door width of a door center, shape (n,)
    """

    distances_m = np.abs(positions_m[:, None] - np.array(door_positions_m)[None, :])
    return np.any(distances_m <= door_width_m / 2.0, axis=1)


def kalman_filter_step(x_m: float, p_m2: float, velocity_mps: float, observed_position_m: float,
                       interval_sec: float, velocity_noise_std_mps: float,
                       position_noise_std_m: float) -> tuple[float, float]:
    """
    Function of one step of the 1 dimensional Kalman filter, as in kalman_filter_1d_pos.py
    predict: x = x + v * dt, p = p + (sigma_v * dt)^2
    update:  k = p / (p + sigma_z^2), x = x + k * (z - x), p = (1 - k) * p

    x_m: estimated position[m], p_m2: its variance[m^2]
    Returns the new position[m] and variance[m^2]
    """

    x_pred = x_m + velocity_mps * interval_sec
    p_pred = p_m2 + (velocity_noise_std_mps * interval_sec) ** 2
    gain = p_pred / (p_pred + position_noise_std_m ** 2)
    return x_pred + gain * (observed_position_m - x_pred), (1.0 - gain) * p_pred


def run_door_scenario() -> tuple[HistogramFilter1d, dict[float, npt.NDArray[np.float64]],
                                 dict[float, float]]:
    """
    Function to run scenario 1: the vehicle localizes itself with doors that look the same
    Returns the filter, the belief at each snapshot time and the true position[m] at each snapshot time
    """

    hf = HistogramFilter1d(WORLD_LENGTH_M, CELL_SIZE_M, INTERVAL_SEC, VELOCITY_NOISE_STD_MPS)
    true_pos_m = START_POSITION_M
    snapshot_steps = {int(round(t / INTERVAL_SEC)): t for t in SNAPSHOT_TIMES_SEC}
    beliefs, true_positions = {}, {}

    for step in range(max(snapshot_steps) + 1):
        if step > 0:
            # the vehicle moves exactly; the filter only knows a noisy velocity
            true_pos_m += VELOCITY_MPS * INTERVAL_SEC
            noisy_velocity_mps = VELOCITY_MPS + np.random.randn() * VELOCITY_NOISE_STD_MPS
            hf.predict(noisy_velocity_mps)

            at_door = bool(is_at_door(np.array([true_pos_m]), DOOR_POSITIONS_M, DOOR_WIDTH_M)[0])
            correct = np.random.rand() < CORRECT_READING_PROBABILITY
            door_seen = at_door if correct else not at_door
            hf.update(hf.door_likelihood(door_seen, DOOR_POSITIONS_M, DOOR_WIDTH_M,
                                         CORRECT_READING_PROBABILITY))

        if step in snapshot_steps:
            beliefs[snapshot_steps[step]] = hf.belief.copy()
            true_positions[snapshot_steps[step]] = true_pos_m

    return hf, beliefs, true_positions


def run_comparison_scenario() -> tuple[HistogramFilter1d, float, float, float]:
    """
    Function to run scenario 2: histogram filter and Kalman filter with the same noisy
    position observations
    Returns the histogram filter, the Kalman filter's position[m] and variance[m^2],
    and the true position[m] at the end
    """

    hf = HistogramFilter1d(WORLD_LENGTH_M, CELL_SIZE_M, INTERVAL_SEC, VELOCITY_NOISE_STD_MPS)
    # a very wide Gaussian is the Kalman filter's version of "I don't know where I am"
    kf_x_m, kf_p_m2 = WORLD_LENGTH_M / 2.0, 1.0e4
    true_pos_m = START_POSITION_M

    for _ in range(int(round(COMPARISON_TIME_LIMIT_SEC / INTERVAL_SEC))):
        true_pos_m += VELOCITY_MPS * INTERVAL_SEC
        noisy_velocity_mps = VELOCITY_MPS + np.random.randn() * VELOCITY_NOISE_STD_MPS
        observed_position_m = true_pos_m + np.random.randn() * POSITION_NOISE_STD_M

        hf.predict(noisy_velocity_mps)
        hf.update(hf.position_likelihood(observed_position_m, POSITION_NOISE_STD_M))
        kf_x_m, kf_p_m2 = kalman_filter_step(kf_x_m, kf_p_m2, noisy_velocity_mps,
                                             observed_position_m, INTERVAL_SEC,
                                             VELOCITY_NOISE_STD_MPS, POSITION_NOISE_STD_M)

    return hf, kf_x_m, kf_p_m2, true_pos_m


def main() -> bool:
    """
    main function
    """

    print(__file__ + " start!!")

    np.random.seed(42)

    hf, beliefs, true_positions = run_door_scenario()
    hf_cmp, kf_x_m, kf_p_m2, cmp_true_pos_m = run_comparison_scenario()

    # initialize plot: 4 moments of scenario 1, then the comparison of scenario 2
    fig = plt.figure(figsize=(10, 11))
    titles = ["Start: uniform belief", "After the first door: one peak per door",
              "After moving on: the peaks move together", "After the second door: one peak"]
    door_left_m = [d - DOOR_WIDTH_M / 2.0 for d in DOOR_POSITIONS_M]
    for i, (time_sec, title) in enumerate(zip(SNAPSHOT_TIMES_SEC, titles)):
        ax = fig.add_subplot(5, 1, i + 1)
        for left_m in door_left_m:
            ax.axvspan(left_m, left_m + DOOR_WIDTH_M, color="tab:orange", alpha=0.3, zorder=3,
                       label="Door" if left_m == door_left_m[0] else None)
        ax.bar(hf.cell_centers_m, beliefs[time_sec], width=CELL_SIZE_M, color="tab:blue",
               label="Belief")
        ax.axvline(true_positions[time_sec], color="r", lw=2, label="True Position")
        ax.set_xlim(0.0, WORLD_LENGTH_M)
        ax.set_ylabel("Probability")
        ax.set_title(f"t = {time_sec:.1f} s, {title}")
        ax.grid(True)
        if i == 0:
            ax.legend(loc="upper right")

    ax_cmp = fig.add_subplot(5, 1, 5)
    kf_pdf = np.exp(-0.5 * (hf_cmp.cell_centers_m - kf_x_m) ** 2 / kf_p_m2) \
        / np.sqrt(2.0 * np.pi * kf_p_m2)
    ax_cmp.bar(hf_cmp.cell_centers_m, hf_cmp.density(), width=CELL_SIZE_M, color="tab:blue",
               label="Histogram Filter")
    ax_cmp.plot(hf_cmp.cell_centers_m, kf_pdf, color="k", lw=2, label="Kalman Filter")
    ax_cmp.axvline(cmp_true_pos_m, color="r", lw=2, label="True Position")
    ax_cmp.set_xlim(cmp_true_pos_m - 3.0, cmp_true_pos_m + 3.0)
    ax_cmp.set_xlabel("Position[m]")
    ax_cmp.set_ylabel("Density[1/m]")
    ax_cmp.set_title(f"t = {COMPARISON_TIME_LIMIT_SEC:.1f} s, noisy position observations: "
                     "both filters agree")
    ax_cmp.grid(True)
    ax_cmp.legend(loc="upper right")
    fig.tight_layout()

    if "--save-png" in sys.argv:
        fig.savefig(FIGURE_PATH)

    # only when show plot flag is true, show output graph
    # when unit test is executed, this flag become false
    # and the graph is not shown
    if show_plot:
        plt.show()
    plt.close(fig)

    return True


# execute main process
if __name__ == "__main__":
    main()
