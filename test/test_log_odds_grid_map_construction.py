"""
Test of the log-odds occupancy grid map construction, compared with the binary grid map

Author: Akshaj V Nair
"""

from pathlib import Path
import sys
import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/mapping/log_odds_grid_map_construction")
import log_odds_grid_map_construction as simulation


def test_simulation():
    simulation.show_plot = False

    binary, log_odds = simulation.main()

    # cells the moving obstacle went through, away from the static obstacles
    start_x_m, start_y_m = simulation.MOVING_OBSTACLE_START_XY_M
    trail = [(start_x_m, y_m) for y_m in np.arange(start_y_m + 1.0, start_y_m + 6.0, 1.0)]

    def binary_occupied(x_m, y_m):
        index = binary.map.map.calculate_vector_index_from_position(x_m, y_m)
        return binary.map.map.get_grid_data(index).get_data() > 0.5

    def log_odds_occupied(x_m, y_m):
        return log_odds.map.get_probability_at(x_m, y_m) > 0.5

    # the binary map keeps the trail; the log-odds map clears more of it
    binary_trail = sum(binary_occupied(x_m, y_m) for x_m, y_m in trail)
    log_odds_trail = sum(log_odds_occupied(x_m, y_m) for x_m, y_m in trail)
    assert binary_trail > log_odds_trail
