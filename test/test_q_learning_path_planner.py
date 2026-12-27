"""
test_q_learning_path_planner.py

Unit tests for valid moves and rewards on a small Q-learning grid.

Author: mrorobot
"""

import sys
from math import sqrt
from pathlib import Path

import numpy as np
import pytest

COMPONENTS = Path(__file__).resolve().parents[1] / "src" / "components"
sys.path.append(str(COMPONENTS / "plan" / "q_learning"))
sys.path.append(str(COMPONENTS / "visualization"))
from min_max import MinMax
from q_learning_path_planner import QLearningPathPlanner


@pytest.fixture
def planner(tmp_path):
    grid = np.zeros((3, 3))
    grid[0, 1] = 1
    map_file = tmp_path / "grid.npy"
    np.save(map_file, grid)
    return QLearningPathPlanner(
        start=(0.5, 0.5),
        goal=(2.5, 2.5),
        map_file=map_file,
        x_lim=MinMax(0, 3),
        y_lim=MinMax(0, 3),
        gif_name=None,
        n_episodes=1,
    )


def test_valid_moves_do_not_cut_obstacle_corners(planner):
    def moves(cell):
        actions = planner.valid_actions[planner.node_id(cell)]
        return {planner.actions[a][:2] for a in actions}

    # The obstacle at (0, 1) blocks both upward diagonals from the centre.
    assert moves((0, 0)) == {(1, 0)}
    assert moves((1, 1)) == {(1, 0), (0, -1), (0, 1), (1, -1), (1, 1)}
    assert moves((0, 1)) == set()


def test_step_rewards_progress_revisits_and_reaching_the_goal(planner):
    start = planner.node_id((0, 0))
    neighbour = planner.node_id((1, 0))
    # Moving down one cell reduces the distance to the goal from sqrt(8) to sqrt(5).
    expected_reward = -1 + 0.05 * (sqrt(8) - sqrt(5))
    state, reward, done = planner.step(start, action_id=1, visited=set())
    assert state == neighbour
    assert reward == pytest.approx(expected_reward)
    assert not done

    state, reward, done = planner.step(start, action_id=1, visited={neighbour})
    assert state == neighbour
    assert reward == pytest.approx(expected_reward - 0.25)
    assert not done

    centre = planner.node_id((1, 1))
    state, reward, done = planner.step(centre, action_id=7, visited=set())
    assert state == planner.node_id((2, 2))
    assert reward == pytest.approx(-sqrt(2) + 0.05 * sqrt(2) + 120)
    assert done
