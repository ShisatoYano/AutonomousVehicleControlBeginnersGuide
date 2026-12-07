"""
ransac_line_fitting.py

Title: Line Fitting with RANSAC
Description: Fits a line to a wall in a LiDAR scan with RANSAC and compares it with least squares
Author: jay23606
"""

# import path setting
import numpy as np
import sys
from pathlib import Path
import matplotlib.pyplot as plt

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "state")
sys.path.append(abs_dir_path + relative_path + "obstacle")
sys.path.append(abs_dir_path + relative_path + "sensors")
sys.path.append(abs_dir_path + relative_path + "sensors/lidar")
sys.path.append(abs_dir_path + relative_path + "detection/ransac")


# import component modules
from state import State
from obstacle import Obstacle
from obstacle_list import ObstacleList
from sensors import Sensors
from sensor_parameters import SensorParameters
from omni_directional_lidar import OmniDirectionalLidar
from ransac_line_fitter import RansacLineFitter, least_squares_line


# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True


def angle_error_deg(line: np.ndarray, true_line: np.ndarray) -> float:
    """
    Angle error between two lines, ignoring the direction of each line
    line: Line coefficients [a, b, c] of a x + b y + c = 0
    true_line: True line coefficients [a, b, c]
    return: Angle error[deg]
    """

    # direction of a line (b, -a) has angle atan2(-a, b)
    angle_rad = np.arctan2(-line[0], line[1])
    true_angle_rad = np.arctan2(-true_line[0], true_line[1])
    # lines have no direction, so wrap the difference to [-90, 90) deg
    diff_rad = (angle_rad - true_angle_rad + np.pi / 2) % np.pi - np.pi / 2
    return float(np.rad2deg(abs(diff_rad)))


def sense_scan_points(small_obstacles: list[Obstacle]) -> np.ndarray:
    """
    Sense a wall and the small obstacles in front of it with LiDAR
    small_obstacles: Small obstacles placed in front of the wall
    return: Points array, shape (2, N), [x_m, y_m] in each column, in the sensor frame
    """

    # create obstacle instances: a thin wall from x = -10 m to 10 m and the small obstacles in front of it
    # (length_m and width_m are half sizes, so the wall spans y = 7.5 m to 8.5 m)
    obst_list = ObstacleList()
    obst_list.add_obstacle(Obstacle(State(x_m=0.0, y_m=8.0), length_m=10, width_m=0.5))
    for obstacle in small_obstacles:
        obst_list.add_obstacle(obstacle)

    # sense the obstacles with LiDAR installed at the origin of the sensor frame
    lidar = OmniDirectionalLidar(obst_list, SensorParameters())
    sensors = Sensors(lidar=lidar)
    state = State()
    sensors.install(state)
    sensors.update_data(state)
    points = sensors.get_point_cloud_from_lidar()
    return np.array([np.ravel(point.get_point_array()) for point in points], dtype=np.float64).T


def main():
    """
    Main process function
    """

    # fix the seed of the LiDAR noise so that the results are the same in every run
    np.random.seed(0)

    # the LiDAR sees the near face of the wall at y = 7.5 m (a = 0, b = 1, c = -7.5)
    true_line = np.array([0.0, 1.0, -7.5])
    threshold_m, max_iterations = 0.1, 100
    p_success = 0.99

    # two scenes with different numbers of small obstacles (outliers) in front of the wall
    scenes = [
        ("many outliers", [Obstacle(State(x_m=5.0, y_m=4.0), length_m=0.5, width_m=0.5),
                           Obstacle(State(x_m=-4.0, y_m=3.0), length_m=0.5, width_m=0.5),
                           Obstacle(State(x_m=12.0, y_m=5.0), length_m=0.5, width_m=0.5)]),
        ("few outliers", [Obstacle(State(x_m=5.0, y_m=4.0), length_m=0.5, width_m=0.5)]),
    ]

    for scene_index, (name, small_obstacles) in enumerate(scenes):
        points_xy = sense_scan_points(small_obstacles)

        # fit a line with RANSAC and with least squares for comparison
        ransac = RansacLineFitter(distance_threshold_m=threshold_m, max_iterations=max_iterations, seed=0)
        ransac_line, inlier_mask = ransac.fit(points_xy)
        ls_line = least_squares_line(points_xy)

        # the points on the wall lie within 1 m of its center line y = 8.0 m, and the small obstacles are below y = 5.0 m,
        # so the outlier ratio is counted from the scene, not from the inliers found by RANSAC
        wall_mask = np.abs(points_xy[1] - 8.0) < 1.0
        w_ratio = np.count_nonzero(wall_mask) / points_xy.shape[1]

        # number of iterations N = log(1 - p) / log(1 - w^2) for success probability p and inlier ratio w
        required_iterations = np.log(1.0 - p_success) / np.log(1.0 - w_ratio ** 2)
        print(f"[{name}] points: {points_xy.shape[1]}, RANSAC inliers: {np.count_nonzero(inlier_mask)}, "
              f"outlier ratio: {1.0 - w_ratio:.2f}")
        print(f"[{name}] angle error RANSAC: {angle_error_deg(ransac_line, true_line):.3f} deg")
        print(f"[{name}] angle error least squares: {angle_error_deg(ls_line, true_line):.3f} deg")
        print(f"[{name}] iterations N for p={p_success}, w={w_ratio:.2f}: {required_iterations:.1f}")

        # draw only the first scene
        if scene_index > 0: continue

        # draw the scan and the lines
        fig, ax = plt.subplots()
        ax.set_aspect("equal")
        ax.set_xlim(-15, 15)
        ax.set_ylim(-5, 15)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.scatter(points_xy[0, inlier_mask], points_xy[1, inlier_mask], s=8, c="tab:blue", label="inliers")
        ax.scatter(points_xy[0, ~inlier_mask], points_xy[1, ~inlier_mask], s=8, c="tab:gray", label="outliers")

        # draw each line over the x range of the plot
        t_m = np.array([-40.0, 60.0])
        for line, color, style, label in [(true_line, "k", ":", "true wall"),
                                          (ransac_line, "tab:red", "-", "RANSAC"),
                                          (ls_line, "tab:green", "--", "least squares")]:
            foot_xy = -line[2] * line[:2]  # the point of the line closest to the origin
            dir_xy = np.array([line[1], -line[0]])
            ax.plot(foot_xy[0] + t_m * dir_xy[0], foot_xy[1] + t_m * dir_xy[1],
                    color=color, linestyle=style, label=label)
        ax.legend(loc="upper left")
        ax.set_title("Line fitting with RANSAC and least squares")

        # plot figure is not shown when executed as unit test
        if show_plot: plt.show()
        plt.close(fig)


# execute main process
if __name__ == "__main__":
    main()
