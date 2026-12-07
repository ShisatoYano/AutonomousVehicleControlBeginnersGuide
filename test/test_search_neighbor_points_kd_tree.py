"""
Unit test of searching neighbor points simulation by k-d tree

Author: Shisato Yano
"""

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/perception/point_cloud_search")
import search_neighbor_points_kd_tree


def test_simulation(monkeypatch):
    """The drawn circle and the neighbor lines use the same search radius."""
    monkeypatch.setattr(search_neighbor_points_kd_tree, "show_plot", False)
    search_neighbor_points_kd_tree.main()
    figure = plt.gcf()
    try:
        axes = figure.axes[0]
        sources = np.vstack([line.get_xydata() for line in axes.lines if line.get_marker() == "o"])
        targets = np.vstack([line.get_xydata() for line in axes.lines if line.get_marker() == "x"])
        segments = [line.get_xydata() for line in axes.lines if line.get_linestyle() == "-"]
        circles = [patch for patch in axes.patches if isinstance(patch, Circle)]

        assert len(circles) == len(targets) == 3
        assert "Search radius = 0.2" in axes.get_title()
        for circle, target in zip(circles, targets):
            np.testing.assert_array_equal(circle.center, target)
            assert circle.radius == 0.2
            assert not circle.get_fill()
            drawn = sorted(tuple(start) for start, end in segments if np.array_equal(end, target))
            expected = sorted(tuple(point) for point in sources
                              if np.linalg.norm(point - target) <= circle.radius)
            assert drawn == expected
    finally:
        plt.close(figure)
