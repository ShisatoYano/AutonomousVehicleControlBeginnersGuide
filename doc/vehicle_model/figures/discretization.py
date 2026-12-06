"""
discretization.py

Figure of the discretization error of equation (4): the exact circle of a
vehicle driving at a constant speed and yaw rate, and the positions computed
step by step with a small and a large time step. The update is the vehicle
state of the simulation, imported from src/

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


def simulate(dt: float) -> np.ndarray:
    """Positions with State.update() for a = 0: move along the heading of the start of each step"""
    # 5 m/s (18 km/h) stays inside the speed limits of State, so they don't change the result
    state = State(speed_mps=V)
    for _ in range(int(round(T / dt))):
        state.update(accel_mps2=0.0, yaw_rate_rps=OMEGA, time_s=dt)
    return np.column_stack((state.x_history, state.y_history))


fig = plt.figure()
ax = fig.add_subplot()
ax.set_aspect("equal")

radius = V / OMEGA
angles = np.linspace(0.0, 2 * np.pi, 400)
ax.plot(radius * np.sin(angles), radius * (1 - np.cos(angles)), color=style.COURSE, label="exact circle")

fine = simulate(0.1)
coarse = simulate(1.0)
ax.plot(fine[:, 0], fine[:, 1], ".", color=style.VEHICLE, markersize=3, label=r"$\Delta t = 0.1$ s")
ax.plot(coarse[:, 0], coarse[:, 1], "o-", color=style.ERROR, markersize=4, linewidth=1.0, label=r"$\Delta t = 1.0$ s")

ax.set_xlabel("x [m]")
ax.set_ylabel("y [m]")
ax.legend(loc="center")
