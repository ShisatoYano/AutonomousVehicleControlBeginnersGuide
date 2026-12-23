"""
discretization_error.py

Figure of the measured discretization error of equation (4): the largest
distance from the exact position at the same time during one turn, for several
time steps, on log-log axes. The update is the vehicle state of the
simulation, imported from src/

Author: Shisato Yano
"""

import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

import figure_style as style

COMPONENTS = Path(__file__).absolute().parents[3] / "src" / "components"
sys.path.append(str(COMPONENTS / "state"))
from state import State

V = 5.0       # speed [m/s]
OMEGA = 0.5   # yaw rate [rad/s]
T = 2 * np.pi / OMEGA  # one full turn [s]
TIME_STEPS = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0]  # [s]


def max_error(dt: float) -> float:
    """Largest distance between State.update() with a = 0 and the exact position on the circle at the same time"""
    # 5 m/s (18 km/h) stays inside the speed limits of State, so they don't change the result
    state = State(speed_mps=V)
    largest = 0.0
    for i in range(1, int(T / dt) + 1):
        state.update(accel_mps2=0.0, yaw_rate_rps=OMEGA, time_s=dt)
        t = i * dt
        x_exact = V / OMEGA * np.sin(OMEGA * t)
        y_exact = V / OMEGA * (1 - np.cos(OMEGA * t))
        largest = max(largest, np.hypot(state.x_m - x_exact, state.y_m - y_exact))
    return largest


errors = [max_error(dt) for dt in TIME_STEPS]

fig = plt.figure()
ax = fig.add_subplot()
# The reference line is drawn first so that the measured points stay visible on top of it
ax.loglog(TIME_STEPS, V * np.array(TIME_STEPS), "--", color=style.COURSE, linewidth=1.0,
          label=r"$v\,\Delta t$, the distance of one step")
ax.loglog(TIME_STEPS, errors, "o", color=style.ERROR, label="equation (4), measured")
ax.axvline(0.1, color=style.VEHICLE, linewidth=1.0, linestyle=":")
ax.annotate(r"default $\Delta t = 0.1$ s", (0.1, 0.5), (0.13, 0.15), color=style.VEHICLE)

top = ax.secondary_xaxis("top", functions=(lambda dt: OMEGA * dt, lambda angle: angle / OMEGA))
top.set_xlabel(r"$\omega\,\Delta t$ [rad]")

ax.set_xlabel(r"$\Delta t$ [s]")
ax.set_ylabel("largest position error [m]")
ax.legend(loc="upper left")
