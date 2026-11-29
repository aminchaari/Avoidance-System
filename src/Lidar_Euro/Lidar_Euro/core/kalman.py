"""
kalman.py : Kalman filter to track ONE opponent in 2D (x, y).

Pure Python + numpy, no ROS imports, so you can test it on a laptop.

State (what the filter remembers):   [x, y, vx, vy]
Doubt (P):                           4x4 table, "how unsure am I"

Two steps, as explained:
  predict : time passes  -> move the state forward, doubt GROWS
  update  : detection    -> blend guess and detection, doubt SHRINKS

You only tune:
  accel_std : how unpredictable the opponent is   (this builds Q)
  r_std     : how noisy each lidar is             (this builds R, one per lidar)
"""
import numpy as np


class KalmanTracker:
    def __init__(self,
                 accel_std=3.0,       # m/s^2, typical surprise acceleration of the opponent
                 init_vel_std=1.0,    # m/s, how unsure we are of the speed at first sight
                 gate_d2=9.21,        # reject detections beyond this (99% for 2 values)
                 max_lost=1.5,        # s without accepted detection -> forget the track
                 max_rejects=5):      # this many rejections in a row -> restart the track
        self.accel_std = accel_std
        self.init_vel_std = init_vel_std
        self.gate_d2 = gate_d2
        self.max_lost = max_lost
        self.max_rejects = max_rejects

        # H: the lidar only sees x and y, not the speed
        self.H = np.array([[1.0, 0.0, 0.0, 0.0],
                           [0.0, 1.0, 0.0, 0.0]])
        self.I = np.eye(4)

        self.x = np.zeros(4)          # state [x, y, vx, vy]
        self.P = np.eye(4)            # doubt
        self.t_last = 0.0             # time of the last accepted detection
        self.initialized = False
        self.rejects = 0

    # ------------------------------------------------------------------
    # building blocks
    # ------------------------------------------------------------------
    def _F(self, dt):
        """How time moves the state: position += speed * dt."""
        return np.array([[1.0, 0.0, dt, 0.0],
                         [0.0, 1.0, 0.0, dt],
                         [0.0, 0.0, 1.0, 0.0],
                         [0.0, 0.0, 0.0, 1.0]])

    def _Q(self, dt):
        """Extra doubt added while time passes ("the opponent may accelerate")."""
        q = self.accel_std ** 2
        a = q * dt ** 4 / 4.0
        b = q * dt ** 3 / 2.0
        c = q * dt ** 2
        return np.array([[a, 0, b, 0],
                         [0, a, 0, b],
                         [b, 0, c, 0],
                         [0, b, 0, c]])

    def _predict(self, x, P, dt):
        """STEP 1: move the state forward, doubt grows. Returns new (x, P)."""
        F = self._F(dt)
        x = F @ x
        P = F @ P @ F.T + self._Q(dt)
        return x, P

    def _start(self, zx, zy, t, r_std):
        """First detection (or restart): adopt it, speed unknown."""
        self.x = np.array([zx, zy, 0.0, 0.0])
        self.P = np.diag([r_std ** 2, r_std ** 2,
                          self.init_vel_std ** 2, self.init_vel_std ** 2])
        self.t_last = t
        self.initialized = True
        self.rejects = 0

    # ------------------------------------------------------------------
    # public API
    # ------------------------------------------------------------------
    def update(self, zx, zy, t, r_std):
        """
        Call when a detection arrives (from ANY lidar).
          zx, zy : position in the table frame (m)
          t      : time of the SCAN (s), not the time you received it
          r_std  : noise of the lidar that produced it (m), e.g. 0.03 for LD19
        Returns True if the detection was used, False if rejected.
        """
        if not self.initialized or (t - self.t_last) > self.max_lost:
            self._start(zx, zy, t, r_std)
            return True

        dt = t - self.t_last
        if dt <= 0.0:                       # older than what we already processed: skip
            return False

        # predict up to the time of the detection
        x_pred, P_pred = self._predict(self.x, self.P, dt)

        R = np.eye(2) * r_std ** 2          # this lidar's noise
        z = np.array([zx, zy])

        y = z - self.H @ x_pred             # residual: how wrong was my guess
        S = self.H @ P_pred @ self.H.T + R  # total doubt = my doubt + lidar doubt
        S_inv = np.linalg.inv(S)

        # gate: is this detection believable given my current doubt?
        d2 = float(y @ S_inv @ y)
        if d2 > self.gate_d2:
            self.rejects += 1
            if self.rejects >= self.max_rejects:     # we may be the ones who are wrong
                self._start(zx, zy, t, r_std)
                return True
            return False

        K = P_pred @ self.H.T @ S_inv       # gain: automatic alpha and beta
        self.x = x_pred + K @ y             # fix position AND speed
        self.P = (self.I - K @ self.H) @ P_pred   # doubt shrinks
        self.P = (self.P + self.P.T) / 2.0  # keep it symmetric (numerical hygiene)
        self.t_last = t
        self.rejects = 0
        return True

    def get(self, t):
        """
        Estimate at any time t (call as often as you want, e.g. 50 Hz).
        Does NOT change the filter, it only extrapolates.
        Returns dict: x, y, vx, vy, pos_std (m), lost (bool).
        """
        if not self.initialized:
            return None
        dt = max(t - self.t_last, 0.0)
        x, P = self._predict(self.x, self.P, dt)
        pos_std = float(np.sqrt((P[0, 0] + P[1, 1]) / 2.0))
        return {"x": float(x[0]), "y": float(x[1]),
                "vx": float(x[2]), "vy": float(x[3]),
                "pos_std": pos_std,
                "lost": dt > self.max_lost}