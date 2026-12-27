"""
mpc_vs_mppi.py

Figure that compares MPC and MPPI on the same course: the driven paths and the
steering angle over time. It reads the runs of mpc_path_tracking and
mppi_path_tracking (25 s, with their own settings) from the CSV files in ../data,
which ../data/mpc_vs_mppi_record.py writes

Author: Shisato Yano
"""

from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

import figure_style as style

DATA_DIR = Path(__file__).absolute().parents[1] / "data"

course = np.loadtxt(DATA_DIR / "mpc_vs_mppi_course.csv", delimiter=",", skiprows=1)
runs = np.genfromtxt(DATA_DIR / "mpc_vs_mppi.csv", delimiter=",", names=True)

# Controller -> (positions of the rear axle (m x 2) [m], steering angle of every step [rad])
RUNS = {label: (np.column_stack((runs[f"{key}_x_m"], runs[f"{key}_y_m"])), runs[f"{key}_steer_rad"][:-1])
        for label, key in (("MPC", "mpc"), ("MPPI", "mppi"))}

# Numbers quoted in the text: controller -> (average distance [m], largest distance [m],
# root mean square of the step-to-step change of the steering [rad])
RESULTS = {}
for label, (path, steers) in RUNS.items():
    distance = np.linalg.norm(path[:, None, :] - course[None, :, :], axis=2).min(axis=1)
    RESULTS[label] = (distance.mean(), distance.max(), np.sqrt(np.mean(np.diff(steers) ** 2)))

COLORS = {"MPC": style.VEHICLE, "MPPI": style.ESTIMATE}

fig, (path_ax, steer_ax) = plt.subplots(2, 1, figsize=(6.4, 7.6), height_ratios=(1.6, 1.0),
                                        layout="constrained")
fig.suptitle("MPC vs MPPI path tracking: same course, same error weights")

path_ax.plot(course[:, 0], course[:, 1], "--", color=style.COURSE, label="course")
for label, (path, _) in RUNS.items():
    mean, largest, _ = RESULTS[label]
    path_ax.plot(path[:, 0], path[:, 1], color=COLORS[label],
                 label=f"{label}: {mean:.2f} m from the course on average, {largest:.1f} m at most")
path_ax.plot(*course[0], "o", color=style.OBSTACLE, label="start")
path_ax.set_aspect("equal")
path_ax.set_xlabel("x [m]")
path_ax.set_ylabel("y [m]")
path_ax.set_title("Driven path (25 s)")

for label, (_, steers) in RUNS.items():
    steer_ax.plot(runs["time_s"][:-1], steers, color=COLORS[label], linewidth=1.3,
                  label=f"{label}: {RESULTS[label][2]:.3f} rad RMS change per step")
steer_ax.set_xlabel("time [s]")
steer_ax.set_ylabel(r"steering angle $\delta$ [rad]")
steer_ax.set_title("Steering input")
steer_ax.set_ylim(-0.6, 1.0)  # room for the legend above the limit of 0.523 rad

path_ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False, fontsize=10)
steer_ax.legend(loc="upper center", ncol=1, frameon=False, fontsize=10)

if __name__ == "__main__":
    for label, (mean, largest, change) in RESULTS.items():
        print(f"{label}: average {mean:.3f} m, largest {largest:.3f} m, steering change {change:.3f} rad")
    plt.show()
