"""
config.py — All tunable constants for the Eurobot avoidance system.
Grouped by subsystem. Import as: from Lidar_Euro.core.config import *
"""

# ── Field includes  ──
from math import hypot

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
OPP_RADIUS = hypot(0.15,0.15)      # adversary body radius (m)

# ── LD19 fixed pose on the field (balise mount) ──
LD19_X = 1.502
LD19_Y = -0.045
LD19_YAW = -0.005         # radians
LD19_ANGLE_SIGN = -1.0  # scan direction correction
LD19_SCAN_TOPIC = '/ld19_scan'
LD19_R_STD = 0.03       # measurement noise std (m) for Kalman fusion

# ── RPLIDAR A1 pose on the robot (robot-mounted) ──
A1_OFFSET_X = 0.0       # mounting offset X in robot frame (m)
A1_OFFSET_Y = 0.0       # mounting offset Y in robot frame (m)
A1_YAW = 0.0            # mounting yaw offset relative to robot heading (rad)
A1_ANGLE_SIGN = 1.0     # scan direction correction (verify on hardware)
A1_SCAN_TOPIC = '/a1_scan'
A1_SCAN_HZ = 6.7
A1_SCAN_DURATION = 1.0 / A1_SCAN_HZ  # ~0.149 s deskew window
A1_MIN_RANGE = 0.10     # m - ignore robot self-hits
A1_MAX_RANGE = 2.00     # m - limit range on field
A1_R_STD = 0.20         # measurement noise std (m) for Kalman fusion

# ── Beacon detection ──
MIN_RANGE = 0.15
MAX_RANGE = 3.60
CLUSTER_GAP = 0.10     # max Euclidean gap inside one cluster (m)
MAX_INDEX_GAP = 3       # max missing beam indices between cluster points
MIN_POINTS = 3          # minimum beams hitting a valid beacon
MIN_CHORD = 0.03        # beacon chord lower bound (m)
MAX_CHORD = 0.18        # beacon chord upper bound (m)
WALL_MASK_MARGIN = 0.05 # how close to wall = masked (m)

# ── Alpha-beta tracker ──
ALPHA = 0.6             # position smoothing gain
BETA = 0.2              # velocity smoothing gain
SIGMA_MEAS = 0.03       # measurement noise floor (m)
A_UNC = 0.5             # uncertainty growth acceleration (m/s²)
GATE_BASE = 0.45        # gating base radius (m)
V_OPP_MAX = 2.0         # clamp opponent speed (m/s)
TRACK_TIMEOUT = 1.0     # no measurement → kill track (s)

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
