"""
path_planning_checks.py

Author: Adam Amzar

Checks shared by the path planning simulation tests. The course is the smoothed
path the vehicle follows, so an error in the planner, in the thinning of the path
or in the smoothing makes them fail. The obstacles are compared by their real
rectangles, not by the occupancy grid the planner reads, so an error in the grid
makes them fail too.
"""

import numpy as np

# One cell of the occupancy grid, the accuracy a planner can reach the goal with
MAX_DISTANCE_TO_ENDS_M = 0.5
# The 1.5 m clearance the simulations add around each obstacle, less one cell
MIN_CLEARANCE_M = 1.0


def distance_to_obstacle_m(course, obstacle) -> float:
    """
    Smallest distance from a course to an obstacle's rectangle
    course: Course object whose points are checked
    obstacle: Obstacle object, a rectangle rotated by its yaw angle
    Return: Distance[m], 0.0 when a course point is inside the obstacle
    """

    diff_x_m = np.array(course.x_array) - obstacle.state.get_x_m()
    diff_y_m = np.array(course.y_array) - obstacle.state.get_y_m()
    cos_yaw, sin_yaw = np.cos(obstacle.state.get_yaw_rad()), np.sin(obstacle.state.get_yaw_rad())
    outside_length_m = np.maximum(np.abs(cos_yaw * diff_x_m + sin_yaw * diff_y_m) - obstacle.length_m, 0.0)
    outside_width_m = np.maximum(np.abs(-sin_yaw * diff_x_m + cos_yaw * diff_y_m) - obstacle.width_m, 0.0)
    return float(np.min(np.hypot(outside_length_m, outside_width_m)))


def assert_course_planned(course, obstacle_list, start_m: tuple[float, float], goal_m: tuple[float, float]) -> None:
    """
    Assert that a planned course connects the start and the goal and keeps away from the obstacles
    course: Course object made from the planned path
    obstacle_list: ObstacleList object of the simulation
    start_m: Start position (x, y)[m]
    goal_m: Goal position (x, y)[m]
    """

    assert np.hypot(course.x_array[0] - start_m[0], course.y_array[0] - start_m[1]) < MAX_DISTANCE_TO_ENDS_M
    assert np.hypot(course.x_array[-1] - goal_m[0], course.y_array[-1] - goal_m[1]) < MAX_DISTANCE_TO_ENDS_M

    assert obstacle_list.get_list()
    assert min(distance_to_obstacle_m(course, obstacle) for obstacle in obstacle_list.get_list()) > MIN_CLEARANCE_M
