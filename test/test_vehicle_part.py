"""
Unit test of vehicle_part.py

Author: Abdulrhman Yaghi
GitHub: https://github.com/Abdulrhman-yaghi
"""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/vehicle")
from vehicle_part import VehiclePart

# The part's outline is the single point (1, 0) in its own frame, and the part
# sits at (2, 1) in the vehicle frame
OUTLINE_XY = np.array([[1.0], [0.0]])
OFFSET_X_M = 2.0
OFFSET_Y_M = 1.0

# The vehicle is at (0, 1), facing the global +y axis (yaw = pi/2), and steers
# by pi/2
POSE = np.array([[0.0], [1.0], [np.pi / 2]])
STEER_RAD = np.pi / 2

# Rotating by pi/2 counterclockwise turns a point (x, y) into (-y, x)


def test_fixed_part_ignores_steering():
    part = VehiclePart(OUTLINE_XY, OFFSET_X_M, OFFSET_Y_M, steerable=False)

    # The part doesn't turn with the steering, so (1, 0) is only moved by the
    # offset: (1 + 2, 0 + 1) = (3, 1) in the vehicle frame.
    # The vehicle's yaw turns it to (-1, 3), and its position moves it to
    # (-1 + 0, 3 + 1) = (-1, 4)
    outline = part.transformed_outline(POSE, STEER_RAD)

    assert outline.shape == (2, 1)
    assert outline[:, 0] == pytest.approx([-1.0, 4.0])


def test_steerable_part_turns_with_steering():
    part = VehiclePart(OUTLINE_XY, OFFSET_X_M, OFFSET_Y_M, steerable=True)

    # The part first turns with the steering: (1, 0) becomes (0, 1), then the
    # offset moves it to (0 + 2, 1 + 1) = (2, 2) in the vehicle frame.
    # The vehicle's yaw turns it to (-2, 2), and its position moves it to
    # (-2 + 0, 2 + 1) = (-2, 3)
    outline = part.transformed_outline(POSE, STEER_RAD)

    assert outline.shape == (2, 1)
    assert outline[:, 0] == pytest.approx([-2.0, 3.0])
