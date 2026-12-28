"""
lqr_controller.py

Author: Shisato Yano
"""

#import path setting
import sys
from pathlib import Path
from math import tan, atan2
import numpy as np
import scipy.linalg as la

abs_dir_path = str(Path(__file__).absolute().parent)
relative_path = "/../../../components/"

sys.path.append(abs_dir_path + relative_path + "common")

#import component modules
from angle_lib import pi_to_pi


class LqrController:
    """
    Controller class by LQR(Linear Quadratic Regulator) algorithm
    """

    def __init__(self, spec, course=None):
        """
        Constructor
        spec: VehicleSpecification object
        course: Course data and logic object

        MAX_STEER_RAD: Limit of |delta|[rad], default 1.4. At +-pi/2
        tan(delta) crosses its singularity, so a limit below pi/2 keeps the
        yaw rate's direction the same as the steering angle's. It is not the
        steering limit of a real car, which is much smaller.
        """

        self.WHEEL_BASE_M = spec.wheel_base_m

        self.SCALE_R = 4.0
        self.WEIGHT_MAT_Q = np.eye(5)
        self.WEIGHT_MAT_R = self.SCALE_R * np.eye(2)
        self.MAX_ITERATION = 150
        self.THRESHOLD = 0.01
        # target speed[m/s] allowed per meter left to the end of the course[1/s]
        self.STOP_SPEED_SLOPE_PS = 0.2
        self.MAX_STEER_RAD = 1.4

        self.course = course
        self.target_course_index = 0
        self.target_accel_mps2 = 0.0
        self.target_speed_mps = 0.0
        self.target_yaw_rate_rps = 0.0
        self.target_steer_rad = 0.0

        self.prev_error_lat_m = 0.0
        self.prev_error_yaw_rad = 0.0

    def _calculate_target_course_index(self, state):
        """
        Private function to calculate target point's index on course
        state: Vehicle's state object
        """
        
        nearest_index = self.course.search_nearest_point_index(state)
        self.target_course_index = nearest_index

    def _calculate_tracking_error(self, state):
        """
        Private function to calculate tracking error against target point on the course
        state: Vehicle's state object
        """

        error_lon_m, error_lat_m, error_yaw_rad = self.course.calculate_lonlat_error(state, self.target_course_index)
        return error_lon_m, error_lat_m, error_yaw_rad

    def _decide_target_speed_mps(self):
        """
        Private function to decide target speed[m/s]
        The speed of the target point is limited by the distance left to the end of the course
        """

        # distance along the course from the target point to the last point
        x_left_m = self.course.x_array[self.target_course_index:]
        y_left_m = self.course.y_array[self.target_course_index:]
        distance_left_m = np.sum(np.hypot(np.diff(x_left_m), np.diff(y_left_m)))

        # The speed feedback below corrects only about half of the speed error per second
        # (gain g of about 0.49 1/s), too slowly to follow the course's steep slowdown over
        # its last 10 m. With a target speed of k * d, the distance left d behaves like a
        # damped spring with damping ratio sqrt(g / (4 k)). A larger slope k passes the end
        # faster and stops further past it, and a smaller one approaches the end too slowly
        # to stop within the simulation. With k = 0.2 the vehicle stops about 0.9 m past the end.
        speed_limit_mps = self.STOP_SPEED_SLOPE_PS * distance_left_m
        self.target_speed_mps = min(self.course.point_speed_mps(self.target_course_index), speed_limit_mps)

    def _solve_riccati_equation(self, A, B):
        """
        Private function to solve discrete algebraic riccati equation
        x[t+1] = A x[t] + B u[t]
        A: Matrix A in state equation
        B: Matrix B in state equation
        """

        x = self.WEIGHT_MAT_Q
        x_next = self.WEIGHT_MAT_Q

        for i in range(self.MAX_ITERATION):
            x_next = A.T @ x @ A - A.T @ x @ B @ \
                     la.inv(self.WEIGHT_MAT_R + B.T @ x @ B) @ \
                     B.T @ x @ A + self.WEIGHT_MAT_Q
            
            if (abs(x_next - x)).max() < self.THRESHOLD:
                break

            x = x_next
        
        return x_next

    def _calculate_control_gain(self, A, B):
        """
        Private function to calculate control gain
        cost = sum(x[t].T * Q * x[t] + u[t].T * R * u[t])
        A: Matrix A in state equation
        B: Matrix B in state equation
        """

        X = self._solve_riccati_equation(A, B)

        gain = la.inv(B.T @ X @ B + self.WEIGHT_MAT_R) @ (B.T @ X @ A)

        return gain

    def _calculate_control_input(self, state, error_lat_m, error_yaw_rad, time_s):
        """
        Private function to calculate yaw rate input
        state: Vehicle's state object
        error_lat_m: Lateral error against reference course[m]
        error_yaw_rad: Yaw angle error against reference course[rad]
        time_s: Simulation interval time[sec]
        """

        curr_spd = state.get_speed_mps()
        trgt_curv = self.course.point_curvature(self.target_course_index)

        # A = [1.0, dt, 0.0, 0.0, 0.0
        #      0.0, 0.0, v, 0.0, 0.0]
        #      0.0, 0.0, 1.0, dt, 0.0]
        #      0.0, 0.0, 0.0, 0.0, 0.0]
        #      0.0, 0.0, 0.0, 0.0, 1.0]
        A = np.zeros((5, 5))
        A[0, 0] = 1.0
        A[0, 1] = time_s
        A[1, 2] = curr_spd
        A[2, 2] = 1.0
        A[2, 3] = time_s
        A[4, 4] = 1.0

        # B = [0.0, 0.0
        #     0.0, 0.0
        #     0.0, 0.0
        #     v/L, 0.0
        #     0.0, dt]
        B = np.zeros((5, 2))
        B[3, 0] = curr_spd / self.WHEEL_BASE_M
        B[4, 1] = time_s

        gain = self._calculate_control_gain(A, B)

        # state vector
        x = np.zeros((5, 1))
        x[0, 0] = error_lat_m # lateral error against course
        x[1, 0] = (error_lat_m - self.prev_error_lat_m) / time_s # derivative of lateral error
        x[2, 0] = error_yaw_rad # yaw angle error against course
        x[3, 0] = (error_yaw_rad - self.prev_error_yaw_rad) / time_s # derivative of yaw angle error
        x[4, 0] = curr_spd - self.target_speed_mps # speed error against target value
        self.prev_error_lat_m = error_lat_m
        self.prev_error_yaw_rad = error_yaw_rad

        # feedback input vector
        # [[steering angle],
        #  [acceleration]]
        feedback_input = -gain @ x

        # target steering angle
        feedforward_steer = atan2(self.WHEEL_BASE_M * trgt_curv, 1)
        feedback_steer = pi_to_pi(feedback_input[0, 0])
        self.target_steer_rad = feedforward_steer + feedback_steer
        # Keep |delta| inside the limit, where tan(delta) keeps its sign.
        self.target_steer_rad = max(-self.MAX_STEER_RAD, min(self.MAX_STEER_RAD, self.target_steer_rad))

        # target yaw rate
        self.target_yaw_rate_rps = curr_spd * tan(self.target_steer_rad) / self.WHEEL_BASE_M

        # target acceleration
        self.target_accel_mps2 = feedback_input[1, 0]

    def update(self, state, time_s):
        """
        Function to update data for path tracking
        state: Vehicle's state object
        time_s: Simulation interval time[sec]
        """

        if not self.course: return

        self._calculate_target_course_index(state)

        self._decide_target_speed_mps()

        _, error_lat_m, error_yaw_rad = self._calculate_tracking_error(state)

        self._calculate_control_input(state, error_lat_m, error_yaw_rad, time_s)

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
