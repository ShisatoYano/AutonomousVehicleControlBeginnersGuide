"""
course_curvature_plot.py

Author: Pham Tran Gia Hung
"""

from typing import Protocol, Sequence

import matplotlib.pyplot as plt
import numpy as np
import numpy.typing as npt
from matplotlib.figure import Figure


class Course(Protocol):
    """
    What plot_course_and_curvature reads from a course
    """

    # read-only, so a course holding lists or arrays fits
    @property
    def x_array(self) -> Sequence[float]: ...

    @property
    def y_array(self) -> Sequence[float]: ...

    @property
    def curvature_array(self) -> Sequence[float]: ...


def distance_along(x_array: Sequence[float], y_array: Sequence[float]) -> npt.NDArray[np.float64]:
    """
    Function to get distance[m] along a course from its points
    x_array, y_array: Points of course
    Return: (number of points,)
    """

    steps = np.hypot(np.diff(x_array), np.diff(y_array))
    return np.concatenate(([0.0], np.cumsum(steps)))


def plot_course_and_curvature(course: Course, title: str,
                              joint_s_array: Sequence[float] | None = None) -> Figure:
    """
    Function to plot a course and its curvature against distance, one above the other.
    Every course with x_array, y_array and curvature_array can use it.
    course: Course object
    title: Title of figure
    joint_s_array: Distances[m] where segments of course meet, drawn as dashed lines
    Return: Figure object
    """

    s = distance_along(course.x_array, course.y_array)
    joint_s_array = joint_s_array or []
    joint_indices = [int(np.argmin(np.abs(s - joint_s))) for joint_s in joint_s_array]

    fig, (ax_xy, ax_k) = plt.subplots(2, 1, figsize=(8, 9))
    fig.suptitle(title)

    ax_xy.plot(course.x_array, course.y_array, "-r", label="Course")
    if joint_indices:
        ax_xy.plot([course.x_array[i] for i in joint_indices],
                   [course.y_array[i] for i in joint_indices], "ob", label="Joints")
    ax_xy.set_aspect("equal")
    ax_xy.grid(True)
    ax_xy.set_xlabel("X[m]")
    ax_xy.set_ylabel("Y[m]")
    ax_xy.legend()

    ax_k.plot(s, course.curvature_array, "-r", label="Curvature")
    for joint_s in joint_s_array:
        ax_k.axvline(joint_s, color="b", linestyle="--", linewidth=0.8)
    ax_k.grid(True)
    ax_k.set_xlabel("Distance along course[m]")
    ax_k.set_ylabel("Curvature[1/m]")
    ax_k.legend()

    fig.tight_layout()
    return fig
