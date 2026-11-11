"""
tracker.py — Alpha-beta filter for opponent position tracking.
Pure Python, no ROS. Maintains state between calls.
"""
import math


class AlphaBetaTracker:
    """
    Tracks one opponent using an alpha-beta filter.
    Predict at high rate, update when a new detection arrives.
    """

    def __init__(self, cfg):
        """cfg: config module with ALPHA, BETA, SIGMA_MEAS, A_UNC, GATE_BASE, V_OPP_MAX, TRACK_TIMEOUT."""
        self.cfg = cfg
        # State
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.sigma = cfg.SIGMA_MEAS
        self.valid = False
        self.last_meas_time = None

    def predict(self, dt):
        """Advance position by velocity * dt. Grow uncertainty with age."""
        self.x += self.vx * dt
        self.y += self.vy * dt

        # Uncertainty grows quadratically with age since last measurement
        if self.last_meas_time is not None:
            # sigma is recomputed from scratch each predict; age tracked externally
            pass
        # (sigma growth applied in get_state via age parameter)

    def _age(self, now):
        """Seconds since last measurement."""
        if self.last_meas_time is None:
            return float('inf')
        return now - self.last_meas_time

    def gate(self, mx, my, stamp):
        """Accept measurement only if within gating radius."""
        dist = math.hypot(mx - self.x, my - self.y)
        threshold = self.cfg.GATE_BASE + 3.0 * self.sigma
        return dist <= threshold

    def update(self, mx, my, stamp):
        """
        Alpha-beta correction.
        First measurement initializes position directly.
        """
        if self.last_meas_time is None:
            # First detection: snap to measurement
            self.x = mx
            self.y = my
            self.vx = 0.0
            self.vy = 0.0
            self.last_meas_time = stamp
            self.valid = True
            self.sigma = self.cfg.SIGMA_MEAS
            return

        dt_m = stamp - self.last_meas_time
        if dt_m <= 0.0:
            return

        # Residual
        rx = mx - self.x
        ry = my - self.y

        # Position correction
        self.x += self.cfg.ALPHA * rx
        self.y += self.cfg.ALPHA * ry

        # Velocity correction
        self.vx += (self.cfg.BETA / dt_m) * rx
        self.vy += (self.cfg.BETA / dt_m) * ry

        # Clamp opponent speed
        speed = math.hypot(self.vx, self.vy)
        if speed > self.cfg.V_OPP_MAX:
            scale = self.cfg.V_OPP_MAX / speed
            self.vx *= scale
            self.vy *= scale

        self.last_meas_time = stamp
        self.valid = True
        self.sigma = self.cfg.SIGMA_MEAS

    def check_timeout(self, now):
        """Kill track if no measurement for too long."""
        if self._age(now) > self.cfg.TRACK_TIMEOUT:
            self.valid = False

    def get_state(self, stamp):
        """
        Return [stamp, x, y, vx, vy, sigma, valid] array.
        Sigma grows quadratically with age.
        """
        age = self._age(stamp)
        sigma = self.cfg.SIGMA_MEAS + 0.5 * self.cfg.A_UNC * age * age
        self.sigma = sigma
        return [stamp, self.x, self.y, self.vx, self.vy,
                sigma, 1.0 if self.valid else 0.0]
