"""
line_arc_course_plot.py

Title: Course of Lines and Arcs
Description: Builds a course of straight lines and circular arcs and plots its curvature, which jumps at every joint
Author: Pham Tran Gia Hung
"""

# import path setting
import sys
from pathlib import Path
from math import pi
import matplotlib.pyplot as plt

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "course/line_arc_course")
sys.path.append(abs_dir_path + relative_path + "course/course_curvature_plot")

# import component modules
from line_arc_course import LineArcCourse
from course_curvature_plot import plot_course_and_curvature


# flag to show plot figure
# when executed as unit test, this flag is set as false
show_plot = True


def main() -> None:
    """
    Main process function
    """

    # (length[m], curvature[1/m]): line, left turn of radius 10m, line, right turn of radius 8m, line
    segments = [
        (20.0, 0.0),
        (10.0 * pi / 2.0, 1.0 / 10.0),
        (15.0, 0.0),
        (8.0 * pi / 2.0, -1.0 / 8.0),
        (20.0, 0.0),
    ]
    course = LineArcCourse(segments, target_speed_kmph=20)

    fig = plot_course_and_curvature(course, "Course of lines and arcs", course.joint_s_array)

    if show_plot:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    main()
