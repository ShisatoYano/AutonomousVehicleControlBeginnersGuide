"""
Unit tests for GradientPathPlanner coordinate conversion and boundary gradients.
"""

import json
import sys
from pathlib import Path

import pytest

sys.path.append(
    str(Path(__file__).absolute().parent) + "/../src/components/plan/gradient"
)
from gradient_path_planner import GradientPathPlanner


def _make_planner(tmp_path):
    potential_file = tmp_path / "potential.json"
    potential_file.write_text(
        json.dumps(
            {
                "metadata": {
                    "resolution": 1.0,
                    "width": 4,
                    "height": 3,
                    "origin": [0.0, 0.0],
                },
                "goal_pos": [3.5, 1.5],
                "potential_grid": [[0.0, 1.0, 2.0, 3.0]] * 3,
            }
        ),
        encoding="utf-8",
    )
    return GradientPathPlanner(str(potential_file), start=(0.5, 0.5))


def test_world_to_grid_rejects_positions_outside_left_and_bottom_edges(tmp_path):
    planner = _make_planner(tmp_path)

    assert planner._world_to_grid(-0.5, 0.5) is None
    assert planner._world_to_grid(0.5, -0.5) is None
    assert planner._world_to_grid(0.5, 0.5) == (0, 0)


def test_compute_gradient_uses_one_sided_difference_on_left_and_right_edges(tmp_path):
    planner = _make_planner(tmp_path)

    left_grad = tuple(float(g) for g in planner._compute_gradient(0.5, 1.5))
    right_grad = tuple(float(g) for g in planner._compute_gradient(3.5, 1.5))

    assert left_grad == pytest.approx((1.0, 0.0))
    assert right_grad == pytest.approx((1.0, 0.0))
