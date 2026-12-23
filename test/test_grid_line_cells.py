"""
test_grid_line_cells.py

Author: Lenin Mookiah
"""

import sys
from fractions import Fraction
from pathlib import Path
from random import Random

abs_dir_path = str(Path(__file__).absolute().parent)
sys.path.append(abs_dir_path + "/../src/components/mapping/grid")
from grid_line_cells import cells_on_segment


def test_horizontal_segment() -> None:
    # The segment crosses x = 1 and x = 2 while remaining in row 0.
    assert cells_on_segment((0.5, 0.5), (2.5, 0.5), 0.0, 0.0, 1.0) == [
        (0, 0), (1, 0), (2, 0)
    ]


def test_vertical_segment() -> None:
    # The segment crosses y = 1 and y = 2 while remaining in column 0.
    assert cells_on_segment((0.5, 0.5), (0.5, 2.5), 0.0, 0.0, 1.0) == [
        (0, 0), (0, 1), (0, 2)
    ]


def test_diagonal_through_corners_has_the_same_cells_in_reverse() -> None:
    # At each corner, the line touches the two side cells and the diagonal one.
    forward = [(5, 5), (6, 5), (5, 6), (6, 6),
               (7, 6), (6, 7), (7, 7)]
    reverse = [(7, 7), (6, 7), (7, 6), (6, 6),
               (5, 6), (6, 5), (5, 5)]

    assert cells_on_segment((5.0, 5.0), (7.0, 7.0), 0.0, 0.0, 1.0) == forward
    assert cells_on_segment((7.0, 7.0), (5.0, 5.0), 0.0, 0.0, 1.0) == reverse
    assert set(forward) == set(reverse)


def test_segment_ending_on_a_border_in_the_positive_direction() -> None:
    # The endpoint x = 2 belongs to half-open cell 2, so the final crossing counts.
    assert cells_on_segment((0.5, 0.5), (2.0, 0.5), 0.0, 0.0, 1.0) == [
        (0, 0), (1, 0), (2, 0)
    ]


def test_segment_ending_on_a_border_in_the_negative_direction() -> None:
    # Moving left to x = 1 ends in cell 1 and must not step past it into cell 0.
    assert cells_on_segment((2.5, 0.5), (1.0, 0.5), 0.0, 0.0, 1.0) == [
        (2, 0), (1, 0)
    ]


def test_endpoint_tie_advances_only_the_positive_axis() -> None:
    # At t = 1, x steps positively into cell 1 while negative y stays in cell 1.
    assert cells_on_segment((0.5, 2.0), (1.0, 1.0), 0.0, 0.0, 1.0) == [
        (0, 2), (0, 1), (1, 1)
    ]


def test_shallow_segment_cutting_one_corner() -> None:
    # The line crosses (2, 1), touching cells (2, 0) and (1, 1) only at that corner.
    assert cells_on_segment((0.5, 0.25), (2.5, 1.25), 0.0, 0.0, 1.0) == [
        (0, 0), (1, 0), (2, 0), (1, 1), (2, 1)
    ]


def test_zero_length_segment() -> None:
    # A point touches only the half-open cell that contains it.
    assert cells_on_segment((2.25, 3.75), (2.25, 3.75), 0.0, 0.0, 1.0) == [
        (2, 3)
    ]


def test_nonzero_origin_and_half_meter_resolution() -> None:
    # In cell units this is (0.5, 0.5) -> (2.5, 2.5), crossing two corners.
    assert cells_on_segment(
        (10.25, -1.75), (11.25, -0.75), 10.0, -2.0, 0.5
    ) == [
        (0, 0), (1, 0), (0, 1), (1, 1),
        (2, 1), (1, 2), (2, 2)
    ]


def test_non_dyadic_corner_crossing_has_the_same_cells_in_reverse() -> None:
    point1 = (6.869565217391305, 4.9565217391304355)
    point2 = (12.41304347826087, 23.804347826086957)

    # Exactly, the endpoints are (158/23, 114/23) and (571/46, 1095/46).
    # At t = 38/51 the segment is at (11, 19), so it touches side cell
    # (11, 18) at that corner as well as the other side and diagonal cells.
    exact_point1 = (Fraction(158, 23), Fraction(114, 23))
    exact_point2 = (Fraction(571, 46), Fraction(1095, 46))
    corner_t = Fraction(38, 51)
    corner = tuple(
        start + corner_t * (end - start)
        for start, end in zip(exact_point1, exact_point2)
    )
    assert corner == (Fraction(11), Fraction(19))

    forward = cells_on_segment(point1, point2, 0.0, 0.0, 1.0)
    reverse = cells_on_segment(point2, point1, 0.0, 0.0, 1.0)

    assert set(forward) == set(reverse)
    assert reverse == list(reversed(forward))
    assert (11, 18) in forward


def test_random_segments_have_the_same_cells_in_reverse() -> None:
    random = Random(0)
    x_min = -7.25
    y_min = 3.75
    resolution = 0.5
    grid_width = 30 * resolution

    for _ in range(2000):
        point1 = (
            random.uniform(x_min, x_min + grid_width),
            random.uniform(y_min, y_min + grid_width),
        )
        point2 = (
            random.uniform(x_min, x_min + grid_width),
            random.uniform(y_min, y_min + grid_width),
        )
        forward = cells_on_segment(point1, point2, x_min, y_min, resolution)
        reverse = cells_on_segment(point2, point1, x_min, y_min, resolution)

        assert set(forward) == set(reverse)
