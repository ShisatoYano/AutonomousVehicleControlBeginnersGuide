"""
grid_line_cells.py

Author: Lenin Mookiah
"""

import math


def cells_on_segment(
    point1: tuple[float, float],
    point2: tuple[float, float],
    x_min: float,
    y_min: float,
    resolution: float,
) -> list[tuple[int, int]]:
    """Return the grid cells touched by a line segment, in travel order.

    This is a two-dimensional version of the grid traversal described by
    Amanatides and Woo, "A Fast Voxel Traversal Algorithm for Ray Tracing"
    (1987). When the segment passes exactly through a corner, both cells beside
    the corner are included as well as the diagonal cell.

    Args:
        point1: Segment start as ``(x, y)`` in meters.
        point2: Segment end as ``(x, y)`` in meters.
        x_min: World x coordinate of the grid's left edge, in meters.
        y_min: World y coordinate of the grid's bottom edge, in meters.
        resolution: Width and height of each square grid cell, in meters.

    Returns:
        Every touched cell as ``(x index, y index)``, ordered from point1.
    """
    # Plain float tuples, so the comparison below also works for numpy points.
    point1 = (float(point1[0]), float(point1[1]))
    point2 = (float(point2[0]), float(point2[1]))
    # Always walk from the endpoint with smaller x (then smaller y), and reverse
    # the result when needed so both directions make identical decisions.
    reverse_result = point2 < point1
    if reverse_result:
        point1, point2 = point2, point1

    # Work in cell units, so each grid boundary is an integer coordinate.
    x1 = (point1[0] - x_min) / resolution
    y1 = (point1[1] - y_min) / resolution
    x2 = (point2[0] - x_min) / resolution
    y2 = (point2[1] - y_min) / resolution
    dx = x2 - x1
    dy = y2 - y1

    cell_x = math.floor(x1)
    cell_y = math.floor(y1)
    end_cell_x = math.floor(x2)
    end_cell_y = math.floor(y2)
    cells = [(cell_x, cell_y)]

    step_x = 1 if dx > 0 else -1 if dx < 0 else 0
    step_y = 1 if dy > 0 else -1 if dy < 0 else 0

    # t describes progress along the segment: t = 0 is point1 and t = 1 is
    # point2. t_next_x is the t value at which the segment next crosses a
    # vertical cell boundary. The y value has the same meaning for horizontal
    # boundaries.
    if dx != 0:
        next_boundary_x = cell_x + (1 if step_x > 0 else 0)
        t_next_x = (next_boundary_x - x1) / dx
    else:
        t_next_x = math.inf

    if dy != 0:
        next_boundary_y = cell_y + (1 if step_y > 0 else 0)
        t_next_y = (next_boundary_y - y1) / dy
    else:
        t_next_y = math.inf

    while True:
        # Cells are half-open: cell k covers k <= position < k + 1. Therefore,
        # a crossing before the endpoint always counts. At t == 1 it counts
        # only for a positive step, because a point on boundary k belongs to
        # cell k; a negative step would incorrectly move past that endpoint.
        # Stopping each axis at the endpoint's floor applies that rule.
        can_cross_x = cell_x != end_cell_x
        can_cross_y = cell_y != end_cell_y
        if not can_cross_x and not can_cross_y:
            break

        # Ignore an axis once it has reached the endpoint's cell. This also
        # handles a tie at t == 1 where only the other axis's crossing counts.
        next_x = t_next_x if can_cross_x else math.inf
        next_y = t_next_y if can_cross_y else math.inf
        t = min(next_x, next_y)
        # Equivalent corner times can differ by one representable float after
        # division, even though both boundaries meet at the same point.
        corner_tolerance = max(math.ulp(next_x), math.ulp(next_y))
        crosses_corner = math.isclose(
            next_x, next_y, rel_tol=0.0, abs_tol=corner_tolerance
        )
        crosses_x = next_x == t or crosses_corner
        crosses_y = next_y == t or crosses_corner

        if crosses_x and crosses_y:
            # At a corner the segment touches both side cells before entering
            # the diagonal cell, so include all three in that order.
            cells.append((cell_x + step_x, cell_y))
            cells.append((cell_x, cell_y + step_y))
            cell_x += step_x
            cell_y += step_y
            cells.append((cell_x, cell_y))
            next_boundary_x = cell_x + (1 if step_x > 0 else 0)
            next_boundary_y = cell_y + (1 if step_y > 0 else 0)
            t_next_x = (next_boundary_x - x1) / dx
            t_next_y = (next_boundary_y - y1) / dy
        elif crosses_x:
            cell_x += step_x
            cells.append((cell_x, cell_y))
            next_boundary_x = cell_x + (1 if step_x > 0 else 0)
            t_next_x = (next_boundary_x - x1) / dx
        else:
            cell_y += step_y
            cells.append((cell_x, cell_y))
            next_boundary_y = cell_y + (1 if step_y > 0 else 0)
            t_next_y = (next_boundary_y - y1) / dy

    return list(reversed(cells)) if reverse_result else cells
