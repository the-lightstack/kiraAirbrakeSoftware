from numpy.linalg import inv
import numpy as np


ROW_I = 0
COL_I = 1

def shape2d(a):
    s = np.shape(a)
    if len(s) == 0:
        return (1, 1)
    if len(s) == 1:
        return (s[0], 1)     # treat 1D as a column
    return s

class MovementKalmanFilter:
    def __init__(self,x0:np.array,
                    P0: np.array,
                    F:np.array,
                    Q: np.array,
                    B: np.array,

                    R_imu_p: np.array,
                    R_imu_s: np.array,
                    R_baro: np.array,

                    H_imu:np.array,
                    H_baro: np.array): 
        self._x = x0
        self._P = P0
        self._F = F
        self._Q = Q
        self._B = B
        
        self._R_imu_p = R_imu_p
        self._R_imu_s = R_imu_s
        self._R_baro = R_baro

        self._H_imu = H_imu
        self._H_baro = H_baro

        self.count = 0
        # Dimension checking
        
        assert shape2d(self._H_imu.shape)[COL_I] == shape2d(self._x.shape)[ROW_I]
        assert shape2d(self._H_baro.shape)[COL_I] == shape2d(self._x.shape)[ROW_I]

        ## assert self._R_imu_p.shape == (self._H_imu.shape[ROW_I],self._H_imu.shape[ROW_I])
        ## assert self._R_imu_s.shape == (self._H_imu.shape[ROW_I],self._H_imu.shape[ROW_I])
        ## assert self._R_baro.shape == (self._H_baro.shape[ROW_I],self._H_baro.shape[ROW_I]) 
        assert self._P.shape == self._Q.shape
        assert self._F.shape[COL_I] == self._x.shape[ROW_I]


    """
    Predicts what the next values mean will be.
    @param u The users control input.
    @return The estimated state vector and covariance matrix.
    """
    def _predict(self, u: np.array) -> Tuple(np.array, np.array):
        #assert shape2d(self._B.shape)[ROW_I] == shape2d(u.shape)[COL_I]

        x_prio = self._F @ self._x + self._B @ u 
        P_prio = self._F @ self._P @ self._F.T + self._Q
        return x_prio, P_prio

    """
    Uses the measurement to update state and certainties. 
    General function that is template for specific IMU/baro update.
    @param z The measurement to incorporate.
    @param u The users control input.
    """
    def update(self,z_imu_p: Optional[np.array], z_imu_s: Optional[np.array],z_baro: Optional[np.array], u: np.array):

        # Prediction is needed regardless of the measurements provided
        x_pred, P_pred = self._predict(u)
        x_updated, P_updated = x_pred, P_pred

        self.count += 1

        if z_imu_p is not None:
            y = z_imu_p -  self._H_imu @ x_updated # the state/measurement residual
            S = self._H_imu @ P_updated @ self._H_imu.T + self._R_imu_p # The covariance pre-fit residual
            K = P_updated @ self._H_imu.T @ inv(S) # The optimal Kalman gain

            x_post = x_updated + K @ y
            I = np.eye(self._H_imu.shape[1])
            IKH = I - K @ self._H_imu
            P_post = (IKH) @ P_updated @ (IKH.T) + K @ self._R_imu_p @ K.T # Joseph form

            x_updated = x_post
            P_updated = P_post


        if z_imu_s is not None:
            y = z_imu_s -  self._H_imu @ x_updated # the state/measurement residual
            S = self._H_imu @ P_updated @ self._H_imu.T + self._R_imu_s # The covariance pre-fit residual
            K = P_updated @ self._H_imu.T @ inv(S) # The optimal Kalman gain

            x_post = x_updated + K @ y
            I = np.eye(self._H_imu.shape[1])
            IKH = I - K @ self._H_imu
            P_post = (IKH) @ P_updated @ (IKH.T) + K @ self._R_imu_s @ K.T # Joseph form

            x_updated = x_post
            P_updated = P_post

        if z_baro is not None:
            y = z_baro -  self._H_baro @ x_updated # the state/measurement residual
            S = self._H_baro @ P_updated @ self._H_baro.T + self._R_baro # The covariance pre-fit residual
            K = P_updated @ self._H_baro.T / S # The optimal Kalman gain

    


            x_post = x_updated + (K * y).ravel()
            I = np.eye(P_updated.shape[0])
            IKH = I - K @ self._H_baro
            P_post = IKH @ P_updated @ IKH.T + (K @ K.T) * self._R_baro # Joseph form
            P_post = 0.5 * (P_post + P_post.T) # making sure rounding errors don't kill matrix symmetry


            x_updated = x_post
            P_updated = P_post

        ## Update object with new state
        self._x = x_updated
        self._P = P_updated