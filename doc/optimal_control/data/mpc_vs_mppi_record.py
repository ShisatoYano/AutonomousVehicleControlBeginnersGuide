"""
mpc_vs_mppi_record.py

Records the data of figures/mpc_vs_mppi.py: runs the simulations of the book
(mpc_path_tracking and mppi_path_tracking) for 25 s with their own settings, and
writes the course, the positions and the steering angles to the CSV files next to
this script. The figure script only reads them, because running MPPI takes
minutes and the figure scripts run on every build of the book

After a change that affects either simulation, run this from the repository root
and commit the CSV files, then check the numbers quoted in Section 10.4:
    python doc/optimal_control/data/mpc_vs_mppi_record.py
    PYTHONPATH=doc python doc/optimal_control/figures/mpc_vs_mppi.py

Author: Shisato Yano
"""

import runpy
import sys
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")

DATA_DIR = Path(__file__).absolute().parent
SRC = DATA_DIR.parents[2] / "src"
sys.path.append(str(SRC / "components" / "vehicle"))
from four_wheels_vehicle import FourWheelsVehicle

DT = 0.1  # time step of both simulations [s]


def simulate(name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Run a path tracking simulation without animation
    Return the course (n x 2) [m], the positions of the rear axle (m x 2) [m]
    and the steering angle of every step (m - 1) [rad]
    """

    simulation = runpy.run_path(str(SRC / "simulations" / "path_tracking" / name / f"{name}.py"))
    steers = []
    update_control_data = FourWheelsVehicle._update_control_data

    def record(vehicle: FourWheelsVehicle, time_s: float) -> tuple[float, float]:
        inputs = update_control_data(vehicle, time_s)
        steers.append(vehicle.controller.get_target_steer_rad())
        return inputs

    # The simulation keeps no history of the steering angle, so it is recorded here
    FourWheelsVehicle._update_control_data = record
    try:
        simulation["main"].__globals__["show_plot"] = False
        vehicle, course = simulation["main"]()
    finally:
        FourWheelsVehicle._update_control_data = update_control_data
    path = np.column_stack((vehicle.state.x_history, vehicle.state.y_history))
    return np.column_stack((course.x_array, course.y_array)), path, np.array(steers)


def main() -> None:
    course, mpc_path, mpc_steers = simulate("mpc_path_tracking")
    _, mppi_path, mppi_steers = simulate("mppi_path_tracking")

    np.savetxt(DATA_DIR / "mpc_vs_mppi_course.csv", course, fmt="%.6f", delimiter=",",
               header="x_m,y_m", comments="")
    # No steering angle is applied at the last position, so it is nan there
    columns = np.column_stack((DT * np.arange(len(mpc_path)),
                               mpc_path, np.append(mpc_steers, np.nan),
                               mppi_path, np.append(mppi_steers, np.nan)))
    np.savetxt(DATA_DIR / "mpc_vs_mppi.csv", columns, fmt=["%.1f"] + ["%.6f"] * 6, delimiter=",",
               header="time_s,mpc_x_m,mpc_y_m,mpc_steer_rad,mppi_x_m,mppi_y_m,mppi_steer_rad",
               comments="")


if __name__ == "__main__":
    main()
