"""
log_odds_grid_map.py

Author: Akshaj V Nair
"""

import sys
from pathlib import Path
from math import exp, floor

import matplotlib.patches as patches
from matplotlib.axes import Axes

sys.path.append(str(Path(__file__).absolute().parent) + "/../grid")
from grid_map import GridMap
from float_grid import FloatGrid


def bresenham_line(x0_idx: int, y0_idx: int, x1_idx: int, y1_idx: int) -> list[tuple[int, int]]:
    """
    Function to list the grid cells on the line between 2 cells (Bresenham's line algorithm)
    x0_idx, y0_idx: x-y index of the first cell
    x1_idx, y1_idx: x-y index of the last cell
    Return: x-y indices of the cells from the first to the last one, both included
    """

    cells = []
    dx, dy = abs(x1_idx - x0_idx), -abs(y1_idx - y0_idx)
    step_x = 1 if x0_idx < x1_idx else -1
    step_y = 1 if y0_idx < y1_idx else -1
    error = dx + dy
    x_idx, y_idx = x0_idx, y0_idx
    while True:
        cells.append((x_idx, y_idx))
        if x_idx == x1_idx and y_idx == y1_idx:
            return cells
        double_error = 2 * error
        if double_error >= dy:
            error += dy
            x_idx += step_x
        if double_error <= dx:
            error += dx
            y_idx += step_y


class LogOddsGridMap:
    """
    Occupancy grid map whose cells store the log-odds l of being occupied.
    The probability of a cell being occupied is p = 1 - 1 / (1 + exp(l)), so l = 0 means
    unknown (p = 0.5), a positive l means occupied and a negative l means free.

    For each LiDAR return, the ray from the sensor to the point is traced on the grid:
    the cell at the end of the ray gets l_occ added (it is more likely occupied), and the
    cells the ray passes through get l_free added (they are more likely free). l is clamped
    to [l_min, l_max], so a cell can change again: when an obstacle moves away, the rays
    pass through its former cells and clear them.

    Limit: the LiDAR returns only the beams that hit something, so the free space along a
    beam with no return is not updated.
    """

    def __init__(self, width_m: float = 60.0, height_m: float = 60.0, resolution_m: float = 1.0,
                 center_x_m: float = 0.0, center_y_m: float = 0.0,
                 l_occ: float = 0.85, l_free: float = -0.4,
                 l_min: float = -4.0, l_max: float = 4.0):
        """
        Constructor
        width_m: Width size of map[m]
        height_m: Height size of map[m]
        resolution_m: Size of each cell[m]
        center_x_m: Center x position of map[m]
        center_y_m: Center y position of map[m]
        l_occ: Log-odds added to the cell at the end of a ray[-], positive
        l_free: Log-odds added to each cell a ray passes through[-], negative
        l_min: Lower bound of a cell's log-odds[-]
        l_max: Upper bound of a cell's log-odds[-]
        """

        self.map = GridMap(width_m, height_m, resolution_m, center_x_m, center_y_m)
        self.l_occ = l_occ
        self.l_free = l_free
        self.l_min = l_min
        self.l_max = l_max

    def _cell_xy_index(self, x_m: float, y_m: float) -> tuple[int, int]:
        """
        Function to calculate the x-y index of the cell containing a position, even outside the map
        x_m, y_m: Position[m]
        Return: x-y index of the cell
        """

        x_idx = floor((x_m - self.map.left_bottom_x_m) / self.map.resolution_m)
        y_idx = floor((y_m - self.map.left_bottom_y_m) / self.map.resolution_m)
        return x_idx, y_idx

    def _add_log_odds(self, x_idx: int, y_idx: int, value: float) -> None:
        """
        Function to add a log-odds value to a cell, clamped to [l_min, l_max]
        x_idx, y_idx: x-y index of the cell, ignored when it is outside the map
        value: Log-odds value to add[-]
        """

        if not (0 <= x_idx < self.map.width_grids_num and 0 <= y_idx < self.map.height_grids_num):
            return
        vector_index = self.map.calculate_vector_index_from_xy_index(x_idx, y_idx)
        log_odds = self.map.get_grid_data(vector_index).get_data() + value
        self.map.set_grid_data(vector_index, FloatGrid(min(max(log_odds, self.l_min), self.l_max)))

    def update_ray(self, sensor_x_m: float, sensor_y_m: float, point_x_m: float, point_y_m: float) -> None:
        """
        Function to update the map with one LiDAR return
        sensor_x_m, sensor_y_m: Position of the sensor on global coordinate[m]
        point_x_m, point_y_m: Position of the returned point on global coordinate[m]
        """

        sensor_x_idx, sensor_y_idx = self._cell_xy_index(sensor_x_m, sensor_y_m)
        point_x_idx, point_y_idx = self._cell_xy_index(point_x_m, point_y_m)
        cells = bresenham_line(sensor_x_idx, sensor_y_idx, point_x_idx, point_y_idx)

        for x_idx, y_idx in cells[:-1]:
            self._add_log_odds(x_idx, y_idx, self.l_free)
        self._add_log_odds(point_x_idx, point_y_idx, self.l_occ)

    def get_probability(self, vector_index: int) -> float:
        """
        Function to get the probability of a cell being occupied
        vector_index: Index of the cell in 1d vector
        Return: Probability p = 1 - 1 / (1 + exp(l))[-]
        """

        return 1.0 - 1.0 / (1.0 + exp(self.map.get_grid_data(vector_index).get_data()))

    def get_probability_at(self, x_m: float, y_m: float) -> float:
        """
        Function to get the probability of the cell containing a position being occupied
        x_m, y_m: Position on global coordinate[m], inside the map
        Return: Probability of being occupied[-]
        """

        return self.get_probability(self.map.calculate_vector_index_from_position(x_m, y_m))

    def draw_map(self, axes: Axes, elems: list) -> None:
        """
        Function to draw the cells that are more likely occupied than free (p > 0.5),
        darker when p is higher
        axes: Axes object of figure
        elems: List of plot object
        """

        for vector_idx in range(self.map.all_grids_num):
            probability = self.get_probability(vector_idx)
            if probability <= 0.5:
                continue

            center_x, center_y = self.map.calculate_grid_center_xy_pos_from_vector_index(vector_idx)
            rect = patches.Rectangle((center_x - self.map.resolution_m / 2.0,
                                      center_y - self.map.resolution_m / 2.0),
                                     self.map.resolution_m, self.map.resolution_m,
                                     linewidth=0.5, edgecolor='k', facecolor='gray',
                                     alpha=probability)
            axes.add_patch(rect)
            elems.append(rect)
