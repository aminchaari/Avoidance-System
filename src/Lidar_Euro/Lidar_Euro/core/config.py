"""
config.py — All tunable constants for the Eurobot avoidance system.
Grouped by subsystem. Import as: from Lidar_Euro.core.config import *
"""

# ── Field dimensions (meters) ──
FIELD_W = 3.0
FIELD_H = 2.0

# ── Robot footprint (meters, axis-aligned bounding box) ──
ROBOT_W = 0.300
ROBOT_H = 0.300
ROBOT_HALF_W = ROBOT_W / 2.0
ROBOT_HALF_H = ROBOT_H / 2.0

# ── Beacon (opponent cylinder) ──
BEACON_RADIUS = 0.035  # push from front surface to center
OPP_RADIUS = 0.15      # adversary body radius (m)

# ── Lidar fixed pose on the field (balise mount) ──
LIDAR_X = 1.75
LIDAR_Y = -0.07
LIDAR_YAW = 3.6       # radians
ANGLE_SIGN = -1.0      # scan direction correction

# ── Beacon detection ──
MIN_RANGE = 0.20
MAX_RANGE = 1.50
CLUSTER_GAP = 0.10     # max Euclidean gap inside one cluster (m)
MAX_INDEX_GAP = 3       # max missing beam indices between cluster points
MIN_POINTS = 7          # minimum beams hitting a valid beacon
MIN_CHORD = 0.05        # beacon chord lower bound (m)
MAX_CHORD = 0.15        # beacon chord upper bound (m)
WALL_MASK_MARGIN = 0.05 # how close to wall = masked (m)

# ── Alpha-beta tracker ──
ALPHA = 0.5             # position smoothing gain
BETA = 0.1              # velocity smoothing gain
SIGMA_MEAS = 0.03       # measurement noise floor (m)
A_UNC = 0.5             # uncertainty growth acceleration (m/s²)
GATE_BASE = 0.20        # gating base radius (m)
V_OPP_MAX = 2.0         # clamp opponent speed (m/s)
TRACK_TIMEOUT = 1.5     # no measurement → kill track (s)

# ── Safety / braking ──
A_BRAKE = 1.5           # braking deceleration (m/s²)
T_LAT = 0.08            # latency before brakes engage (s)
V_MAX = 1.0             # normal max speed (m/s)
STALE_LIMIT = 0.5       # fallback speed when tracker stale (m/s)
STALE_TIMEOUT = 0.3     # tracker data age → stale (s)
MARGIN = 0.03           # extra clearance around SDF check (m)
SIDE_MARGIN = 0.01      # extra clearance on lateral side (m)
RISE_RATE = 3.0         # max speed-limit increase rate (m/s²)
SPEED_STEP = 0.05       # candidate speed resolution (m/s)
TIME_STEP = 0.05        # braking sweep time resolution (s)

# ── Avoidance state machine ──
STOP_THRESHOLD = 0.05   # speed limit ≤ this → STOPPED (m/s)
REPLAN_WAIT = 1.0       # seconds stopped before requesting replan
