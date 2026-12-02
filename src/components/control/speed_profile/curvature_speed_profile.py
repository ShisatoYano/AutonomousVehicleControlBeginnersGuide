"""
curvature_speed_profile.py

Author: Akshaj V Nair
"""

from math import sqrt


def curvature_speed_profile(
    curvature_array: list[float],
    point_interval_m: float,
    max_speed_mps: float,
    max_lat_accel_mps2: float,
    max_accel_mps2: float,
    start_speed_mps: float | None = None,
    end_speed_mps: float | None = None,
) -> list[float]:
    """
    Function to decide the target speed at each point of a course from its curvature.
    The vehicle slows down in curves so that its lateral acceleration v^2 * |kappa| stays
    within max_lat_accel_mps2, and it never speeds up or brakes harder than max_accel_mps2.

    curvature_array: Curvature of each course point[1/m], shape (N,)
    point_interval_m: Distance between 2 neighboring course points[m]
    max_speed_mps: Maximum speed on a straight part of the course[m/s]
    max_lat_accel_mps2: Maximum lateral acceleration in a curve[m/s2]
    max_accel_mps2: Maximum longitudinal acceleration and deceleration[m/s2]
    start_speed_mps: Speed at the first point[m/s], no constraint when None
    end_speed_mps: Speed at the last point[m/s], for example 0.0 to stop at the goal,
                   no constraint when None
    Return: Target speed of each course point[m/s], shape (N,)
    """

    # 1. Lateral acceleration limit: a_lat = v^2 * |kappa| <= max_lat_accel_mps2
    speed_array = []
    for curvature in curvature_array:
        if abs(curvature) > 0.0:
            speed_array.append(min(max_speed_mps, sqrt(max_lat_accel_mps2 / abs(curvature))))
        else:
            speed_array.append(max_speed_mps)

    if not speed_array:
        return speed_array

    if start_speed_mps is not None:
        speed_array[0] = min(speed_array[0], start_speed_mps)
    if end_speed_mps is not None:
        speed_array[-1] = min(speed_array[-1], end_speed_mps)

    # 2. Backward pass from the end: brake early enough before a slower point,
    #    v_i^2 <= v_(i+1)^2 + 2 * a_max * ds
    for i in range(len(speed_array) - 2, -1, -1):
        reachable_mps = sqrt(speed_array[i + 1] ** 2 + 2.0 * max_accel_mps2 * point_interval_m)
        speed_array[i] = min(speed_array[i], reachable_mps)

    # 3. Forward pass from the start: don't accelerate faster than a_max,
    #    v_i^2 <= v_(i-1)^2 + 2 * a_max * ds
    for i in range(1, len(speed_array)):
        reachable_mps = sqrt(speed_array[i - 1] ** 2 + 2.0 * max_accel_mps2 * point_interval_m)
        speed_array[i] = min(speed_array[i], reachable_mps)

    return speed_array
