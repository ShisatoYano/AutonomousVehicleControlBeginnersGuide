"""
Test of the TTC automatic emergency braking simulation

Author: Lenin Mookiah
"""

from pathlib import Path
import sys

import numpy as np

sys.path.append(
    str(Path(__file__).absolute().parent)
    + "/../src/simulations/path_tracking/aeb_emergency_braking"
)
import aeb_emergency_braking


def test_vehicle_stops_before_obstacle() -> None:
    # LiDAR noise is sampled through scipy.stats.norm.rvs, which uses NumPy's
    # global random number generator.
    np.random.seed(0)
    aeb_emergency_braking.show_plot = False

    vehicle, gap_m = aeb_emergency_braking.main()

    assert vehicle.state.get_speed_mps() == 0.0
    assert gap_m > 0.0
