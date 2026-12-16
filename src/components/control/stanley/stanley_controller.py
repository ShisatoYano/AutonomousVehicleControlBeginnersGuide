"""
stanley_controller.py

Author: Shisato Yano
"""

# import path setting
import sys
from pathlib import Path
from math import sin, cos, tan, atan2, pi

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "state")

#import component modules
from state import State


class StanleyController:
    """
    Controller class by Stanley steering control algorithm

    Stanley measures two errors at the front axle, the heading error
    theta_e and the lateral error e, and turns the front wheels to remove
    both. The state (x, y, theta, v) is given at the rear axle, so the
    front axle is first found the wheelbase L ahead along the heading.
    The equation numbers below are those of section 4.3 of the book:
    https://shisatoyano.github.io/AutonomousVehicleControlBeginnersGuide/path_tracking/stanley.html

    x_f = x + L * cos(theta), y_f = y + L * sin(theta)    (1)
    delta = -(theta_e + atan(k * e / v))    (3)
    omega = v * tan(delta) / L    (4)

    theta_e = theta - theta_r, wrapped into [-pi, pi), where theta_r is the
    course's yaw at the course point nearest to the front axle. It is
    positive when the vehicle points to the left of the course.
    e is the front axle's offset from that course point, measured along the
    vehicle's left direction. It is positive when the front axle is on the
    left of the course. The course computes both errors with (2).
    delta is the steering angle, positive to the left. Both errors are
    positive to the left, so the minus sign in (3) turns the wheels right,
    back toward the course.
    k: CONTROL_GAIN[1/s], v: speed[m/s], L: WHEEL_BASE_M,
    omega: yaw rate input[rad/s]

    Reference
        G. M. Hoffmann, C. J. Tomlin, M. Montemerlo and S. Thrun,
        "Autonomous Automobile Trajectory Tracking for Off-Road Driving:
        Controller Design, Experimental Validation and Racing", American
        Control Conference, 2007.
    """

    def __init__(self, spec, course=None):
        """
        Constructor
        spec: Vehicle specification object, gives the wheelbase L[m] (wheel_base_m)
        course: Course data and logic object
        CONTROL_GAIN is k in (3)[1/s], the gain of the lateral error term.
        A larger k steers back to the course faster, but the vehicle can
        start to weave around it (Limits in 4.3).
        """

        self.SPEED_PROPORTIONAL_GAIN = 1.0
        self.CONTROL_GAIN = 0.5
        self.WHEEL_BASE_M = spec.wheel_base_m
        # delta in (3) is clipped to +-MAX_STEER_RAD before (4) uses tan(delta).
        # Past +-pi/2 the tangent changes sign, so an unclipped delta makes the
        # vehicle turn away from the course instead of back to it. The limit
        # stays clear of pi/2, where tan(delta) still grows fast enough to turn
        # a moderate steering angle into a very large yaw rate.
        self.MAX_STEER_RAD = 1.4

        self.course = course
        self.target_course_index = 0
        self.target_accel_mps2 = 0.0
        self.target_speed_mps = 0.0
        self.target_yaw_rate_rps = 0.0
        self.target_steer_rad = 0.0
    
    def _calculate_front_axle_state(self, state):
        """
        Private function to calculate state of front axle
        x_f = x + L * cos(theta), y_f = y + L * sin(theta)    (1)
        The yaw and the speed are copied from the rear axle.
        state: State object of vehicle's rear axle
        Return state object of vehicle's front axle
        """

        # current rear axle position and pose
        curr_rear_x = state.get_x_m()
        curr_rear_y = state.get_y_m()
        curr_yaw = state.get_yaw_rad()
        curr_spd = state.get_speed_mps()

        # calculate front axle position
        curr_front_x = curr_rear_x + self.WHEEL_BASE_M * cos(curr_yaw)
        curr_front_y = curr_rear_y + self.WHEEL_BASE_M * sin(curr_yaw)
        curr_front_state = State(curr_front_x, curr_front_y, curr_yaw, curr_spd)

        return curr_front_state

    def _calculate_target_course_index(self, state):
        """
        Private function to calculate target point's index on course
        state: State object of vehicle's front axle
        """
        
        nearest_index = self.course.search_nearest_point_index(state)
        self.target_course_index = nearest_index

    def _decide_target_speed_mps(self):
        """
        Private function to decide target speed[m/s]
        """

        self.target_speed_mps = self.course.point_speed_mps(self.target_course_index)

    def _calculate_target_acceleration_mps2(self, state):
        """
        Private function to calculate acceleration input
        state: State object of vehicle's front axle
        """

        diff_speed_mps = self.target_speed_mps - state.get_speed_mps()
        self.target_accel_mps2 = self.SPEED_PROPORTIONAL_GAIN * diff_speed_mps

    def _calculate_tracking_error(self, state):
        """
        Private function to calculate tracking error against target point on the course
        state: State object of vehicle's front axle
        """

        error_lon_m, error_lat_m, error_yaw_rad = self.course.calculate_lonlat_error(state, self.target_course_index)
        return error_lon_m, error_lat_m, error_yaw_rad

    def _calculate_control_input(self, state, error_lat_m, error_yaw_rad):
        """
        Private function to calculate steering angle and yaw rate input
        delta = -(theta_e + atan(k * e / v))    (3)
        omega = v * tan(delta) / L    (4)
        The code writes atan(k * e / v) as atan2(k * e, v), which is the same
        for v > 0, and uses 0 for this term when v = 0.
        state: State object of vehicle's front axle
        error_lat_m: Lateral error against reference course[m]
        error_yaw_rad: Yaw angle error against reference course[rad]
        """

        # calculate steering angle input
        curr_spd = state.get_speed_mps()
        if abs(curr_spd) != 0.0:
            error_steer_rad = atan2(self.CONTROL_GAIN * error_lat_m, curr_spd)
        else:
            error_steer_rad = 0.0
        self.target_steer_rad = -1 * (error_steer_rad + error_yaw_rad)
        # Keep |delta| inside the limit, where tan(delta) keeps its sign (4).
        self.target_steer_rad = max(-self.MAX_STEER_RAD, min(self.MAX_STEER_RAD, self.target_steer_rad))

        # calculate yaw rate input
        self.target_yaw_rate_rps = curr_spd * tan(self.target_steer_rad) / self.WHEEL_BASE_M

    def update(self, state, time_s):
        """
        Function to update data for path tracking
        state: Vehicle's state object
        time_s: Simulation interval time[sec]
        """

        if not self.course: return

        front_axle_state = self._calculate_front_axle_state(state)

        self._calculate_target_course_index(front_axle_state)

        self._decide_target_speed_mps()

        self._calculate_target_acceleration_mps2(front_axle_state)

        _, error_lat_m, error_yaw_rad = self._calculate_tracking_error(front_axle_state)

        self._calculate_control_input(front_axle_state, error_lat_m, error_yaw_rad)

    def get_target_accel_mps2(self):
        """
        Function to get acceleration input[m/s2]
        """
        
        return self.target_accel_mps2

    def get_target_yaw_rate_rps(self):
        """
        Function to get yaw rate input[rad/s]
        """

        return self.target_yaw_rate_rps

    def get_target_steer_rad(self):
        """
        Function to get steering angle input[rad]
        """
        
        return self.target_steer_rad

    def draw(self, axes, elems):
        """
        Function to draw target point on course
        axes: Axes object of figure
        elems: plot object's list
        """

        pass
