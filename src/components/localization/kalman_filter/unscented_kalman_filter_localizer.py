"""
unscented_kalman_filter_localizer.py

Author: Bruno DOKPOMIWA
"""

import sys
import numpy as np
import numpy.typing as npt
import scipy.linalg as spl
from pathlib import Path
from math import cos, sin, sqrt

sys.path.append(str(Path(__file__).absolute().parent) + "/../../state")
sys.path.append(str(Path(__file__).absolute().parent) + "/../../array")
sys.path.append(str(Path(__file__).absolute().parent) + "/../../sensors/gnss")
sys.path.append(str(Path(__file__).absolute().parent) + "/../../common")
from state import State
from plot_lib import draw_covariance_ellipse


class UnscentedKalmanFilterLocalizer:
    """
    Self localization by Unscented Kalman Filter class

    Notation used in the comments below
        x = [x, y, yaw, speed]^T   state vector (4x1)
        u = [accel, yaw rate]^T    input vector (2x1)
        z = [x, y]^T               observation (GNSS position, 2x1)
        P                          covariance matrix of the state (4x4)
        Q                          covariance matrix of the input noise (2x2)
        R                          covariance matrix of the observation noise (2x2)
        n = 4                      dimension of the state (DIM_NUM)
        X_i, i = 0, ..., 2n        sigma points (columns of a 4x9 array)
        G                          Jacobian of the motion model with respect to u (4x2)
        W_m_i, W_c_i               weights of sigma point i for the mean and the covariance

    The EKF propagates the covariance of the state with a Jacobian of the
    motion model. The UKF doesn't linearize the model for this:
    it picks 2n + 1 sigma points around the mean, passes each of them
    through the nonlinear model, and computes the mean and covariance
    of the results as weighted sums (the unscented transform).

    Each cycle has two steps.
        Predict: propagate sigma points of the last estimate with the motion model
            X_i = sigma points of (x_last, P_last)
            X_pred_i = f(X_i, u)
            x_pred = sum_i W_m_i X_pred_i
            P_pred = sum_i W_c_i (X_pred_i - x_pred)(X_pred_i - x_pred)^T + G Q G^T
        f is linear in u, so the input noise adds G Q G^T to P_pred, as in
        the EKF. G = df/du (see _jacobian_G()) is evaluated at the last
        estimated yaw, which neglects the yaw uncertainty in this term.
        Update: correct the prediction with the GNSS observation
            X_i = sigma points of (x_pred, P_pred)
            Z_i = h(X_i)
            z_pred = sum_i W_m_i Z_i
            S = R + sum_i W_c_i (Z_i - z_pred)(Z_i - z_pred)^T
            P_xz = sum_i W_c_i (X_i - x_pred)(Z_i - z_pred)^T
            K = P_xz S^-1
            x_est = x_pred + K (z - z_pred)
            P_est = P_pred - K S K^T

    The motion model f is State.motion_model(). The weights and the sigma
    points are described at _decide_sigma_weights() and
    _generate_sigma_points().

    References
        E. A. Wan, R. van der Merwe, "The unscented Kalman filter for
        nonlinear estimation", Proc. IEEE Adaptive Systems for Signal
        Processing, Communications, and Control Symposium (AS-SPCC), 2000.
        https://doi.org/10.1109/ASSPCC.2000.882463
        S. J. Julier, J. K. Uhlmann, "Unscented filtering and nonlinear
        estimation", Proceedings of the IEEE, 92(3), 2004.
        https://doi.org/10.1109/JPROC.2003.823141
    """

    def __init__(self, accel_noise=0.2, yaw_rate_noise=10.0,
                 obsrv_x_noise=1.0, obsrv_y_noise=1.0,
                 alpha=0.001, beta=2, kappa=0, color='r'):
        """
        Constructor
        accel_noise: Standard deviation of acceleration input noise[m/s^2]
        yaw_rate_noise: Standard deviation of yaw rate input noise[deg/s]
        obsrv_x_noise: Standard deviation of x observation noise[m]
        obsrv_y_noise: Standard deviation of y observation noise[m]
        alpha: UKF's alpha parameter, spread of the sigma points around the mean (small positive value, e.g. 1e-3)[-]
        beta: UKF's beta parameter, prior knowledge of the distribution (2 is optimal for a Gaussian)[-]
        kappa: UKF's kappa parameter, secondary scaling parameter (usually 0)[-]
        color: Color of drawing error covariance ellipse
        """
        
        # state dimension (x, y, yaw, speed)
        self.DIM_NUM = 4
        
        # UKF parameters
        self.ALPHA = alpha
        self.BETA = beta
        self.KAPPA = kappa
        self._decide_sigma_weights()
        
        # noise covariance matrices
        # Q = diag(sigma_accel^2, sigma_yaw_rate^2), yaw rate in [rad/s]
        self.INPUT_NOISE_VAR_MAT = np.diag([accel_noise, np.deg2rad(yaw_rate_noise)]) ** 2
        # R = diag(sigma_x^2, sigma_y^2)
        self.OBSRV_NOISE_VAR_MAT = np.diag([obsrv_x_noise, obsrv_y_noise]) ** 2
        
        # initialize state and covariance
        self.state = np.zeros((self.DIM_NUM, 1))
        self.cov_mat = np.eye(self.DIM_NUM)
        
        self.DRAW_COLOR = color
    
    def _decide_sigma_weights(self):
        """
        Private function to decide weights for each sigma points
        With n = DIM_NUM, the scaling parameter lambda, the weights of the
        2n + 1 sigma points and the factor gamma are
          lambda = alpha^2 (n + kappa) - n
          W_m_0 = lambda / (n + lambda)
          W_c_0 = lambda / (n + lambda) + (1 - alpha^2 + beta)
          W_m_i = W_c_i = 1 / (2 (n + lambda)),  i = 1, ..., 2n
          gamma = sqrt(n + lambda)
        The weights W_m sum to 1, so a weighted sum of the sigma points is a mean.
        STATE_WEIGHTS holds W_m and COV_WEIGHTS holds W_c, both as 1x(2n+1) arrays.
        """
        
        # lambda = alpha^2 (n + kappa) - n
        self.LAMBDA = self.ALPHA**2 * (self.DIM_NUM + self.KAPPA) - self.DIM_NUM
        
        # for 2n + 1 sigma points
        state_weights, cov_weights = [], []
        DIM_LAMBDA = self.DIM_NUM + self.LAMBDA  # n + lambda
        # W_m_0 = lambda / (n + lambda)
        state_weights.append(self.LAMBDA / DIM_LAMBDA)  # i = 0
        # W_c_0 = lambda / (n + lambda) + (1 - alpha^2 + beta)
        cov_weights.append((self.LAMBDA / DIM_LAMBDA) + (1 - self.ALPHA**2 + self.BETA))  # i = 0
        # W_m_i = W_c_i = 1 / (2 (n + lambda)) for i = 1, ..., 2n
        for i in range(2 * self.DIM_NUM):
            state_weights.append(1 / (2 * DIM_LAMBDA))
            cov_weights.append(1 / (2 * DIM_LAMBDA))
        self.STATE_WEIGHTS = np.array([state_weights])
        self.COV_WEIGHTS = np.array([cov_weights])
        
        # for generating sigma points
        # gamma = sqrt(n + lambda)
        self.GAMMA = sqrt(DIM_LAMBDA)
    
    def _generate_sigma_points(self, state, cov):
        """
        Private function to generate sigma points
        With the mean x, its covariance P and n = DIM_NUM:
          X_0     = x
          X_i     = x + gamma (sqrt(P))_i,  i = 1, ..., n
          X_(n+i) = x - gamma (sqrt(P))_i,  i = 1, ..., n
        (sqrt(P))_i is the i-th column of the matrix square root of P.
        state: mean vector x (4x1), the state (x, y, yaw, speed)
        cov: covariance matrix P of state (4x4)
        Return: array of sigma points (4 x 9), one sigma point in each column
        """
        
        # X_0 = x
        sigmas = state
        cov_sqr = spl.sqrtm(cov)  # matrix square root, sqrt(P) sqrt(P) = P
        
        # add each dimension's std to state vector
        # positive direction: X_i = x + gamma (sqrt(P))_i
        for i in range(self.DIM_NUM):
            sigmas = np.hstack((sigmas, state + self.GAMMA * cov_sqr[:, i:i+1]))
        # negative direction: X_(n+i) = x - gamma (sqrt(P))_i
        for i in range(self.DIM_NUM):
            sigmas = np.hstack((sigmas, state - self.GAMMA * cov_sqr[:, i:i+1]))
        return sigmas
    
    def _predict_sigmas_motion(self, sigmas, input, time_s):
        """
        Private function to predict motion of sigma points
        X_pred_i = f(X_i, u) for each sigma point
        sigmas: array of sigma points (4 x 9)
        input: input vector [accel, yaw_rate]^T (2x1)[m/s^2, rad/s]
        time_s: simulation interval time[sec]
        Return: array of motion predicted sigma points (4 x 9)
        """
        
        pred_sigmas = np.zeros_like(sigmas)
        for i in range(sigmas.shape[1]):
            pred_sigmas[:, i:i+1] = State.motion_model(sigmas[:, i:i+1], input, time_s)
        return pred_sigmas
    
    def _predict_state_covariance(self, pred_state, pred_sigmas):
        """
        Private function to predict state covariance from the sigma points
        sum_i W_c_i (X_pred_i - x_pred)(X_pred_i - x_pred)^T
        This is P_pred without the input noise term G Q G^T.
        pred_state: predicted state vector x_pred (4x1)
        pred_sigmas: array of motion predicted sigma points X_pred (4 x 9)
        Return: covariance matrix of the propagated sigma points (4x4)
        """
        
        diff = pred_sigmas - pred_state
        pred_cov = np.zeros((4, 4))
        for i in range(pred_sigmas.shape[1]):
            pred_cov = pred_cov + self.COV_WEIGHTS[0, i] * diff[:, i:i+1] @ diff[:, i:i+1].T
        return pred_cov
    
    def _jacobian_G(self, yaw_rad: float, time_s: float) -> npt.NDArray[np.float64]:
        """
        Private function to calculate jacobian G
        G = df/du: partial derivatives of the motion model f(x, u) with
        respect to the input u = [accel, yaw rate]^T. It maps the input noise
        into the state space. G is matrix B in State.motion_model().
        yaw_rad: Yaw angle of the last estimate[rad]
        time_s: Simulation interval time[sec]
        Return: Jacobian G (4x2)
        """
        
        return np.array([[cos(yaw_rad) * time_s**2 / 2, 0],
                         [sin(yaw_rad) * time_s**2 / 2, 0],
                         [0, time_s],
                         [time_s, 0]])
    
    def _observation_model(self, state):
        """
        Private function of observation model
        h(x) = [x, y]^T: GNSS observes only the position
        state: state vector (x, y, yaw, speed) (4x1)
        Return: predicted observation data (x, y) (2x1)[m]
        """
        
        return np.array([[state[0, 0]], [state[1, 0]]])
    
    def _predict_sigmas_observation(self, sigmas):
        """
        Private function to predict observation at each sigma point
        Z_i = h(X_i)
        sigmas: array of sigma points (4 x 9)
        Return: predicted observation vector at each sigma point (2 x 9)[m]
        """
        
        sigmas_num = sigmas.shape[1]
        obv_sigmas = np.zeros((2, sigmas_num))
        for i in range(sigmas_num):
            obv_sigmas[:, i:i+1] = self._observation_model(sigmas[:, i:i+1])
        return obv_sigmas
    
    def _predict_observation_covariance(self, pred_obv, pred_obv_sigmas, obsrv_noise_cov):
        """
        Private function to predict observation covariance
        S = R + sum_i W_c_i (Z_i - z_pred)(Z_i - z_pred)^T
        pred_obv: predicted observation vector z_pred (2x1)
        pred_obv_sigmas: predicted observation at each sigma point Z (2 x 9)
        obsrv_noise_cov: observation noise covariance matrix R (2x2)
        Return: predicted observation covariance matrix S (2x2)
        """
        
        diff = pred_obv_sigmas - pred_obv
        pred_obv_cov = obsrv_noise_cov
        for i in range(pred_obv_sigmas.shape[1]):
            pred_obv_cov = pred_obv_cov + self.COV_WEIGHTS[0, i] * diff[:, i:i+1] @ diff[:, i:i+1].T
        return pred_obv_cov
    
    def _calculate_correlation_matrix(self, pred_state, pred_sigmas, pred_obv, pred_obv_sigmas):
        """
        Private function to calculate correlation matrix between state and observation
        This is the cross covariance
        P_xz = sum_i W_c_i (X_i - x_pred)(Z_i - z_pred)^T
        pred_state: predicted state vector x_pred (4x1)
        pred_sigmas: sigma points X used to predict the observation (4 x 9)
        pred_obv: predicted observation vector z_pred (2x1)
        pred_obv_sigmas: predicted observation at each sigma point Z (2 x 9)
        Return: correlation matrix P_xz between state and observation (4x2)
        """
        
        sigmas_num = pred_sigmas.shape[1]
        diff_state = pred_sigmas - pred_state
        diff_obv = pred_obv_sigmas - pred_obv
        corr_mat = np.zeros((diff_state.shape[0], diff_obv.shape[0]))
        for i in range(sigmas_num):
            corr_mat = corr_mat + self.COV_WEIGHTS[0, i] * diff_state[:, i:i+1] @ diff_obv[:, i:i+1].T
        return corr_mat
    
    def update(self, state, accel_mps2, yaw_rate_rps, time_s, gnss):
        """
        Function to update data
        state: Last estimated state data
        accel_mps2: Acceleration input from controller[m/s^2]
        yaw_rate_rps: Yaw rate input from controller[rad/s]
        time_s: Simulation interval time[sec]
        gnss: Observation [x, y]^T from GNSS(2x1 array)[m]
        Return: Estimated state vector [x, y, yaw, speed]^T (4x1 array)
        """
        
        last_state = np.array([[state.get_x_m()],
                               [state.get_y_m()],
                               [state.get_yaw_rad()],
                               [state.get_speed_mps()]])
        
        # input with noise
        # u = u_org + noise
        # noise ~ N(0, Q): scale a standard normal vector by sigma = sqrt(Q)
        input_org = np.array([[accel_mps2],
                              [yaw_rate_rps]])
        input_noise = np.sqrt(self.INPUT_NOISE_VAR_MAT) @ np.random.randn(2, 1)
        next_input = input_org + input_noise
        
        # predict motion of sigma points of the last estimate
        # X_i = sigma points of (x_last, P_last),  X_pred_i = f(X_i, u)
        state_sigmas = self._generate_sigma_points(last_state, self.cov_mat)
        pred_sigmas = self._predict_sigmas_motion(state_sigmas, next_input, time_s)
        
        # compute predicted state mean
        # x_pred = sum_i W_m_i X_pred_i
        pred_state = (self.STATE_WEIGHTS @ pred_sigmas.T).T
        
        # compute predicted state covariance
        # P_pred = sum_i W_c_i (X_pred_i - x_pred)(X_pred_i - x_pred)^T + G Q G^T
        # The first term propagates the last uncertainty through the motion
        # model, the second term adds the uncertainty of the input noise.
        jG = self._jacobian_G(last_state[2, 0], time_s)
        pred_cov = self._predict_state_covariance(pred_state, pred_sigmas)
        pred_cov = pred_cov + jG @ self.INPUT_NOISE_VAR_MAT @ jG.T
        
        # predict observation - generate new sigma points from predicted state and covariance
        # X_i = sigma points of (x_pred, P_pred),  Z_i = h(X_i)
        # z_pred = sum_i W_m_i Z_i
        obv_state_sigmas = self._generate_sigma_points(pred_state, pred_cov)
        pred_obv_sigmas = self._predict_sigmas_observation(obv_state_sigmas)
        pred_obv = (self.STATE_WEIGHTS @ pred_obv_sigmas.T).T
        
        # compute predicted observation covariance
        # S = R + sum_i W_c_i (Z_i - z_pred)(Z_i - z_pred)^T  (covariance of the innovation)
        pred_obv_cov = self._predict_observation_covariance(pred_obv, pred_obv_sigmas, self.OBSRV_NOISE_VAR_MAT)
        
        # compute correlation matrix between state and observation
        # P_xz = sum_i W_c_i (X_i - x_pred)(Z_i - z_pred)^T
        corr_mat = self._calculate_correlation_matrix(pred_state, obv_state_sigmas, pred_obv, pred_obv_sigmas)
        
        # kalman gain
        # K = P_xz S^-1
        # Large R (noisy GNSS) makes S large and K small, so the prediction is trusted.
        k = corr_mat @ np.linalg.inv(pred_obv_cov)
        
        # update
        # innovation: z - z_pred (GNSS observation minus predicted one)
        # x_est = x_pred + K (z - z_pred)
        # P_est = P_pred - K S K^T
        inov = gnss - pred_obv
        est_state = pred_state + k @ inov
        est_cov = pred_cov - k @ pred_obv_cov @ k.T
        
        self.state = est_state
        self.cov_mat = est_cov
        
        return est_state
    
    def draw(self, axes, elems, pose):
        """
        Function to draw error covariance ellipse
        axes: Axes objects of figure
        elems: List of plot object
        pose: Vehicle's pose[x, y, yaw]
        """
        
        # ellipse of the x-y block of the 4x4 state covariance
        draw_covariance_ellipse(axes, elems, pose[0, 0], pose[1, 0], self.cov_mat[:2, :2],
                                color=self.DRAW_COLOR)

