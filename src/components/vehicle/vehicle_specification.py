"""
vehicle_specification.py

Author: Shisato Yano
"""

import sys
from pathlib import Path

sys.path.append(str(Path(__file__).absolute().parent) + "/../visualization")
from min_max import MinMax

# The tread is not given directly. It is scaled from the wheel base so that a
# longer vehicle is also drawn wider:
#   tread_m = TREAD_PER_LENGTH * (TREAD_BASE_LENGTH_M + wheel_base_m)
# With the default wheel base of 2.0[m] this gives 0.75[m].
# These values only change how the vehicle is drawn, not how it moves.
TREAD_PER_LENGTH = 0.25
TREAD_BASE_LENGTH_M = 1.0


class VehicleSpecification:
    """
    Vehicle Specification parameters class

    Derived attributes:
    f_edge_m: length[m] from origin to front edge of the body (f_len_m + f_overhang_m)
    r_edge_m: length[m] from origin to rear edge of the body (r_len_m + r_overhang_m)
    wheel_base_m: length[m] between front and rear axle (f_len_m + r_len_m)
    tread_m: half of the distance[m] between left and right edges of the body,
             scaled from wheel_base_m (see TREAD_PER_LENGTH)
    width_m: half of the body's width[m], equal to tread_m
    """

    def __init__(self, f_len_m: float = 2.0, r_len_m: float = 0.0,
                 tire_r_m: float = 0.3, tire_w_m: float = 0.12,
                 axle_half_m: float = 0.5, color: str = 'k',
                 line_w: float = 1.0, line_type: str = '-',
                 area_size_m: float = 10.0,
                 x_lim: MinMax | None = None, y_lim: MinMax | None = None,
                 max_accel_mps2: float = 3.0,
                 f_overhang_m: float = 0.5, r_overhang_m: float = 0.5) -> None:
        """
        Constructor
        f_len_m: length[m] from origin to center of front axle
        r_len_m: length[m] from origin to center of rear axle
        tire_r_m: tire's radius[m]
        tire_w_m: tire's half of width[m]
        axle_half_m: half of axle's length[m], from vehicle's center line to center of each tire
        color: vehicle's color
        line_w: plot line's width
        line_type: plot line's type
        area_size_m: half of the side[m] of the square area shown around the vehicle when zoomed in
        x_lim: min/max values[m] of x-axis when not zoomed in, MinMax(-30, 30) if None
        y_lim: min/max values[m] of y-axis when not zoomed in, MinMax(-30, 30) if None
        max_accel_mps2: maximum acceleration/deceleration[m/s2]
        f_overhang_m: length[m] from center of front axle to front edge of the body
        r_overhang_m: length[m] from center of rear axle to rear edge of the body
        """

        self.f_len_m = f_len_m
        self.f_edge_m = self.f_len_m + f_overhang_m

        self.r_len_m = r_len_m
        self.r_edge_m = self.r_len_m + r_overhang_m

        self.wheel_base_m = self.f_len_m + self.r_len_m
        self.tread_m = TREAD_PER_LENGTH * (TREAD_BASE_LENGTH_M + self.wheel_base_m)
        self.width_m = self.tread_m

        self.tire_r_m = tire_r_m
        self.tire_w_m = tire_w_m
        self.axle_half_m = axle_half_m

        self.color = color
        self.line_w = line_w
        self.line_type = line_type
        self.area_size_m = area_size_m

        # a new MinMax for each instance, so that changing one vehicle's limits
        # does not change the others
        self.x_lim = x_lim if x_lim is not None else MinMax(-30, 30)
        self.y_lim = y_lim if y_lim is not None else MinMax(-30, 30)

        self.max_accel_mps2 = max_accel_mps2
