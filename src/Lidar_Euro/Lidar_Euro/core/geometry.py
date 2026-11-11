"""
geometry.py — Low-level math helpers: angle wrapping, box SDF, lidar-to-map transform.
No ROS, no numpy. Pure Python + math.
"""
import math


def wrap_angle(a):
    """Wrap angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def box_sdf(px, py, half_w, half_h):
    """
    Signed distance from point (px, py) to an axis-aligned box centered at origin.
    Negative means inside the box.
    """
    dx = abs(px) - half_w
    dy = abs(py) - half_h

    # Distance to the closest edge/corner
    outside = math.hypot(max(dx, 0.0), max(dy, 0.0))
    inside = min(max(dx, dy), 0.0)
    return outside + inside


def lidar_to_map(r, theta, lx, ly, lyaw, angle_sign):
    """
    Convert lidar polar (r, theta) to map-frame (x, y).
    angle_sign flips scan direction, lyaw is lidar heading on field.
    """
    a = angle_sign * theta + lyaw
    mx = lx + r * math.cos(a)
    my = ly + r * math.sin(a)
    return mx, my
