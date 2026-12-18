import sys
from pathlib import Path
import pytest

# Add paths to the source directories, following existing tests
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/potential")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")

from potential_field_map import PotentialFieldMap


def test_obstacle_memory_deduplication_and_clear():
    # 1. Create a 10m x 10m map with 1m grid resolution
    #    No attractive potential: zeta=0.0, eta=8.0, rho=4.0
    field = PotentialFieldMap(
        width_m=10.0, height_m=10.0, resolution_m=1.0,
        zeta=0.0, eta=8.0, rho=4.0
    )

    # 2. Add an obstacle at (0.2, 0.3), affecting the cell centered at (0.5, 0.5)
    field.update_map([0.2], [0.3])

    # 3. Check potential value at (2.5, 0.5), which should be 0.25
    idx = field.map.calculate_vector_index_from_position(2.5, 0.5)
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)

    # 4. Add another point (0.7, 0.6) in the same cell; value should stay 0.25
    field.update_map([0.7], [0.6])
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)

    # 5. After clear_memory(), potential should reset to 0
    field.clear_memory()
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.0)

    # 6. Add (0.2, 0.3) again; value should return to 0.25
    field.update_map([0.2], [0.3])
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)
