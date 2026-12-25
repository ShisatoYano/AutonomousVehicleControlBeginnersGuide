"""
Unit test of line_arc_course_plot.py

Author: Pham Tran Gia Hung
"""

import matplotlib as mpl
mpl.use("Agg")
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/simulations/course/line_arc")
import line_arc_course_plot


def test_simulation():
    line_arc_course_plot.show_plot = False

    line_arc_course_plot.main()
