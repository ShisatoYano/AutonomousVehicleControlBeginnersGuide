"""
curvature_speed_profile_tracking.py

Title: Speed Profile from Course Curvature
Description: Slows down in curves to limit lateral acceleration, compared with a constant target speed under Pure Pursuit
Author: Akshaj V Nair
"""

# import path setting
import sys
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "vehicle")
sys.path.append(abs_dir_path + relative_path + "course/cubic_spline_course")
sys.path.append(abs_dir_path + relative_path + "control/pure_pursuit")
sys.path.append(abs_dir_path + relative_path + "control/speed_profile")
sys.path.append(abs_dir_path + relative_path + "common")

# import component modules
from vehicle_specification import VehicleSpecification
from state import State
from four_wheels_vehicle import FourWheelsVehicle
from cubic_spline_course import CubicSplineCourse
from pure_pursuit_controller import PurePursuitController
from curvature_speed_profile import curvature_speed_profile
from save_gif import is_save_gif_enabled


# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True

# course and limits shared by both runs
X_POINTS_M = [0.0, 40.0, 70.0, 80.0, 110.0, 160.0]
Y_POINTS_M = [0.0, 0.0, 20.0, 50.0, 70.0, 70.0]
TARGET_SPEED_KMPH = 40.0
POINT_INTERVAL_M = 0.1
MAX_LAT_ACCEL_MPS2 = 2.0
MAX_ACCEL_MPS2 = 1.0

INTERVAL_SEC = 0.1
MAX_TIME_SEC = 60.0


def run_pure_pursuit(course: CubicSplineCourse) -> dict[str, list[float]]:
    """
    Function to drive a vehicle along a course with Pure Pursuit, without animation
    course: Course object whose speed_array gives the target speed of each point
    Return: Histories of the run, keyed by name, each a list of floats:
            distance_m (traveled distance), speed_mps, lat_accel_mps2 (v^2 * kappa of the
            nearest course point) and lat_error_m (lateral error from the nearest course point)
    """

    spec = VehicleSpecification()
    state = State(color=spec.color)
    vehicle = FourWheelsVehicle(state, spec, controller=PurePursuitController(spec, course))

    history = {"distance_m": [0.0], "speed_mps": [0.0], "lat_accel_mps2": [0.0], "lat_error_m": [0.0]}
    moved = False
    for _ in range(int(MAX_TIME_SEC / INTERVAL_SEC)):
        prev_x_m, prev_y_m = state.get_x_m(), state.get_y_m()
        vehicle.update(INTERVAL_SEC)

        speed_mps = state.get_speed_mps()
        nearest_index = course.search_nearest_point_index(state)
        _, lat_error_m, _ = course.calculate_lonlat_error(state, nearest_index)

        history["distance_m"].append(history["distance_m"][-1] + np.hypot(state.get_x_m() - prev_x_m,
                                                                          state.get_y_m() - prev_y_m))
        history["speed_mps"].append(speed_mps)
        history["lat_accel_mps2"].append(speed_mps ** 2 * course.point_curvature(nearest_index))
        history["lat_error_m"].append(lat_error_m)

        # stop the run once the vehicle has stopped at the end of the course
        if speed_mps > 0.5: moved = True
        if moved and speed_mps <= 0.0: break

    return history


def main() -> dict[str, dict[str, list[float]]]:
    """
    Main process function
    Return: Histories of the 2 runs, keyed by "constant" and "profile" (see run_pure_pursuit),
            plus "limit" with the course's distance_m and curvature-limited speed_mps
    """

    # run 1: the course's own target speed, the same everywhere
    constant_course = CubicSplineCourse(X_POINTS_M, Y_POINTS_M, TARGET_SPEED_KMPH, resolution=POINT_INTERVAL_M)
    constant = run_pure_pursuit(constant_course)

    # run 2: the same course with a speed profile computed from its curvature
    profile_course = CubicSplineCourse(X_POINTS_M, Y_POINTS_M, TARGET_SPEED_KMPH, resolution=POINT_INTERVAL_M)
    profile_course.speed_array = curvature_speed_profile(profile_course.curvature_array,
                                                         POINT_INTERVAL_M,
                                                         max_speed_mps=TARGET_SPEED_KMPH / 3.6,
                                                         max_lat_accel_mps2=MAX_LAT_ACCEL_MPS2,
                                                         max_accel_mps2=MAX_ACCEL_MPS2,
                                                         end_speed_mps=0.0)
    profile = run_pure_pursuit(profile_course)

    # speed allowed by the lateral acceleration limit alone, along the course
    course_distance_m = [i * POINT_INTERVAL_M for i in range(profile_course.length())]
    limit_speed_mps = [min(TARGET_SPEED_KMPH / 3.6, np.sqrt(MAX_LAT_ACCEL_MPS2 / abs(k))) if k != 0.0
                       else TARGET_SPEED_KMPH / 3.6 for k in profile_course.curvature_array]

    fig, axes = plt.subplots(4, 1, figsize=(8, 11))
    axes[0].plot(constant_course.x_array, constant_course.y_array, "--k", label="Course")
    axes[0].plot(X_POINTS_M, Y_POINTS_M, "xk")
    axes[0].set_aspect("equal")
    axes[0].set_xlabel("X[m]")
    axes[0].set_ylabel("Y[m]")

    axes[1].plot(course_distance_m, limit_speed_mps, ":k", label="sqrt(a_lat_max / |kappa|)")
    axes[1].plot(course_distance_m, profile_course.speed_array, "--b", label="Target speed (profile)")
    axes[1].set_ylabel("Speed[m/s]")

    axes[2].axhline(MAX_LAT_ACCEL_MPS2, color="k", linestyle=":", label="a_lat_max")
    axes[2].axhline(-MAX_LAT_ACCEL_MPS2, color="k", linestyle=":")
    axes[2].set_ylabel("Lateral accel v^2*kappa[m/s2]")

    axes[3].set_ylabel("Lateral error[m]")
    axes[3].set_xlabel("Distance[m]")

    for name, run, color in (("Constant speed", constant, "r"), ("Curvature profile", profile, "b")):
        axes[1].plot(run["distance_m"], run["speed_mps"], color, label=name)
        axes[2].plot(run["distance_m"], run["lat_accel_mps2"], color, label=name)
        axes[3].plot(run["distance_m"], run["lat_error_m"], color, label=name)

    for ax in axes:
        ax.grid(True)
        ax.legend(loc="upper right", fontsize="small")
    fig.suptitle("Pure Pursuit with a constant target speed and with a curvature speed profile")
    fig.tight_layout()

    if is_save_gif_enabled():
        fig.savefig(abs_dir_path + "/curvature_speed_profile_tracking.png")

    if show_plot: plt.show()
    plt.close(fig)

    return {"constant": constant, "profile": profile,
            "limit": {"distance_m": course_distance_m, "speed_mps": limit_speed_mps}}


# execute main process
if __name__ == "__main__":
    main()
