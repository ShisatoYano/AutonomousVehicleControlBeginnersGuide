"""
Test of the constructor of MPCController with NumPy array weights
"""

from pathlib import Path
import sys
import numpy as np

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/components/control/mpc"
)
sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/components/vehicle"
)

from mpc_controller import MPCController
from vehicle_specification import VehicleSpecification


def test_constructor_accepts_numpy_array_weights():
    spec = VehicleSpecification(area_size_m=20.0)
    stage = np.array([50.0, 50.0, 1.0, 20.0])
    terminal = np.array([50.0, 50.0, 1.0, 20.0])
    controller = MPCController(
        spec,
        stage_cost_weight=stage,
        terminal_cost_weight=terminal,
    )
    assert np.allclose(controller._sw, stage)
    assert np.allclose(controller._tw, terminal)


def test_empty_weight_list_falls_back_to_default():
    spec = VehicleSpecification(area_size_m=20.0)
    controller = MPCController(spec, stage_cost_weight=[])
    assert np.allclose(controller._sw, [50.0, 50.0, 1.0, 20.0])
