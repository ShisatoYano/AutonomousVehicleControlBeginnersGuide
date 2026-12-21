"""
Test of PsoPathPlanner for obstacle proximity penalty and fitness

Author : Gauransh Kumar Verma
"""

from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/plan/pso")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/visualization")
from pso_path_planner import PsoPathPlanner
from min_max import MinMax


def test_obstacle_proximity_penalty_and_fitness(tmp_path):
    grid = np.zeros((10, 10))
    grid[5, 5] = 1
    map_file = tmp_path / "map.npy"
    np.save(map_file, grid)

    planner = PsoPathPlanner(start=(1.5, 1.5),
                             goal=(8.5, 8.5),
                             map_file=str(map_file),
                             x_lim=MinMax(0, 10),
                             y_lim=MinMax(0, 10),
                             gif_name=None,
                             n_particles=1,
                             max_iter=1)

    assert planner._obstacle_proximity_penalty(np.array([5.5, 5.5])) == pytest.approx(500)
    assert planner._obstacle_proximity_penalty(np.array([4.5, 5.5])) == pytest.approx(15 / 1.1)
    assert planner._obstacle_proximity_penalty(np.array([4.5, 4.5])) == pytest.approx(15 / (np.sqrt(2) + 0.1))
    assert planner._obstacle_proximity_penalty(np.array([3.5, 5.5])) == pytest.approx(0)

    assert planner._fitness(np.array([4.5, 5.5])) == pytest.approx(5 + 15 / 1.1)
    assert planner._fitness(np.array([3.5, 5.5])) == pytest.approx(np.sqrt(5 ** 2 + 3 ** 2))