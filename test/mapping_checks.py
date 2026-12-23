"""
mapping_checks.py

Author: Adam Amzar

Checks shared by the mapping simulation tests. The positions a map marks are
compared with the obstacles' real rectangles, so an error in the LiDAR, in the
transformation to global coordinates or in the grid makes them fail.

The limits follow from the simulations' settings. The LiDAR's distance noise has
a standard deviation of 5 % of the distance, 0.75 m at its 15 m range. 95 % of the
marked positions have to be within two standard deviations plus half of a 1 m grid
cell, 2.0 m, of an obstacle's outline. An obstacle is found when a marked position
is within one 1 m cell of its outline.

The NDT map has 5 m cells and marks the mean of the points in each one, which can
lie off the outline where a cell holds a corner. Its test passes half of its cell,
2.5 m, as the limit.
"""

import numpy as np
import numpy.typing as npt

MAX_DISTANCE_TO_OUTLINE_M = 2.0
MIN_RATIO_ON_OUTLINE = 0.95
MAX_DISTANCE_TO_FIND_M = 1.0


def distance_to_outline_m(points_xy: npt.NDArray[np.float64], obstacle) -> npt.NDArray[np.float64]:
    """
    Distance from each point to the outline of an obstacle's rectangle
    points_xy: Points as a 2xN array (row 0: x[m], row 1: y[m])
    obstacle: Obstacle object, a rectangle rotated by its yaw angle
    Return: Distances[m] as an array of N values, also positive inside the rectangle
    """

    diff_x_m = points_xy[0] - obstacle.state.get_x_m()
    diff_y_m = points_xy[1] - obstacle.state.get_y_m()
    cos_yaw, sin_yaw = np.cos(obstacle.state.get_yaw_rad()), np.sin(obstacle.state.get_yaw_rad())
    over_length_m = np.abs(cos_yaw * diff_x_m + sin_yaw * diff_y_m) - obstacle.length_m
    over_width_m = np.abs(-sin_yaw * diff_x_m + cos_yaw * diff_y_m) - obstacle.width_m
    outside_m = np.hypot(np.maximum(over_length_m, 0.0), np.maximum(over_width_m, 0.0))
    inside_m = np.maximum(-np.maximum(over_length_m, over_width_m), 0.0)
    return outside_m + inside_m


def marked_cells_xy(grid_map, min_value: float) -> npt.NDArray[np.float64]:
    """
    Center positions of the grid cells that are marked in a map
    grid_map: GridMap object whose cells hold a number
    min_value: A cell is marked when its value is this or larger
    Return: Positions as a 2xN array (row 0: x[m], row 1: y[m])
    """

    centers = [grid_map.calculate_grid_center_xy_pos_from_vector_index(index)
               for index in range(grid_map.all_grids_num)
               if grid_map.get_grid_data(index).get_data() >= min_value]
    return np.array(centers, dtype=float).reshape(-1, 2).T


def assert_obstacles_mapped(marked_xy: npt.NDArray[np.float64], obstacle_list,
                            max_distance_m: float = MAX_DISTANCE_TO_OUTLINE_M) -> None:
    """
    Assert that a map marks every obstacle, and almost nothing away from the obstacles
    marked_xy: Positions the map marks as a 2xN array (row 0: x[m], row 1: y[m])
    obstacle_list: ObstacleList object of the simulation
    max_distance_m: Largest distance[m] of a marked position on an outline to that outline
    """

    assert marked_xy.shape[1] > 0
    assert obstacle_list.get_list()
    distances_m = np.array([distance_to_outline_m(marked_xy, obstacle) for obstacle in obstacle_list.get_list()])

    assert np.max(np.min(distances_m, axis=1)) < MAX_DISTANCE_TO_FIND_M
    assert np.mean(np.min(distances_m, axis=0) < max_distance_m) > MIN_RATIO_ON_OUTLINE
