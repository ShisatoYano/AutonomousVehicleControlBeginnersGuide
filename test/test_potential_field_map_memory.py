import sys
from pathlib import Path
import pytest

# 按照仓库现有测试的导包方式添加路径
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/potential")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/mapping/grid")

from potential_field_map import PotentialFieldMap

def test_obstacle_memory_deduplication_and_clear():
    # 1. 创建 10m x 10m，1m 网格的地图，zeta=0.0（无引力），eta=8.0，rho=4.0
    field = PotentialFieldMap(
        width_m=10.0, height_m=10.0, resolution_m=1.0,
        zeta=0.0, eta=8.0, rho=4.0
    )

    # 2. 在 (0.2, 0.3) 处添加障碍物，会影响以 (0.5, 0.5) 为中心的单元格
    field.update_map([0.2], [0.3])

    # 3. 检查 (2.5, 0.5) 处的势能值，应为 0.25
    idx = field.map.calculate_vector_index_from_position(2.5, 0.5)
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)

    # 4. 在同一个单元格内的另一个点 (0.7, 0.6) 再次观测，值应保持 0.25（不重复累加）
    field.update_map([0.7], [0.6])
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)

    # 5. 清除记忆后，势能应归零
    field.clear_memory()
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.0)

    # 6. 重新添加 (0.2, 0.3)，势能恢复为 0.25
    field.update_map([0.2], [0.3])
    assert field.map.get_grid_data(idx).get_data() == pytest.approx(0.25)
