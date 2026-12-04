"""
Test of LiDAR extrinsic parameters calibration by UKF

Author: biggdawg320
"""

from pathlib import Path
import sys

import numpy as np

sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/sensors/lidar")
sys.path.append(str(Path(__file__).absolute().parent) + "/../src/components/common")
from ukf_ext_params_calibrator import UkfExtParamsCalibrator
from matrix_lib import hom_mat_33


def test_longitudinal_update_matches_hand_computed_kalman_gain() -> None:
    # known state/covariance and one vehicle step
    calibrator = UkfExtParamsCalibrator()
    calibrator.state = np.array([[0.5], [0.2], [0.05]])
    calibrator.cov = np.diag([0.01, 0.01, 0.001])

    vehicle_odom_tf = hom_mat_33(0.5, 0.0, np.deg2rad(5.0))

    # sensor odometry chosen so the innovation is (0, 1, 0): the predicted
    # x/yaw observations below are the predicted sensor odometry at the
    # state/covariance above, worked out by hand from the observation
    # model's Jacobian, and the lateral one is offset by exactly 1m. This
    # isolates K[0, 1], the Kalman gain entry the longitudinal state update
    # depends on, so the resulting state[0, 0] is pred_state[0, 0] + K[0, 1].
    sensor_odom_tf = hom_mat_33(0.482205, 1.018740, np.deg2rad(5.0))

    calibrator.calibrate_extrinsic_params(sensor_odom_tf, vehicle_odom_tf)

    # K[0, 1] computed by hand from the sigma points of (pred_state, pred_cov)
    # is 0.00697; using the last covariance's sigma points instead scales it
    # down by sqrt(0.01 / 0.02) to 0.00493
    actual_lon_gain = calibrator.state[0, 0] - 0.5
    err_msg = "cross covariance used the wrong sigma points: K[0,1]={0:.5f}".format(actual_lon_gain)
    np.testing.assert_allclose(actual_lon_gain, 0.00697, atol=5e-4, err_msg=err_msg)
