"""
Test of RANSAC line fitting simulation

Author: Mohammed Shoaib Choudry
"""

from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/perception/ransac_line_fitting")
import ransac_line_fitting


def test_simulation():
    ransac_line_fitting.show_plot = False

    ransac_line_fitting.main()
