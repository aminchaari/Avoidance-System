"""
lidar_sim.py — Pure Python 2D raycasting simulation for Eurobot fixed balise lidar.
Zero ROS dependencies. Simulates 2D LaserScan hitting field borders and circular beacon cylinders.
"""
import math
import random


def ray_table_boundary(ox, oy, dx, dy, field_w=3.0, field_h=2.0):
    """
    Compute intersection distance t > 0 from lidar position (ox, oy)
    to the field perimeter walls (x=0, x=field_w, y=field_h, y=0).
    Properly handles balise mounted just outside table at y <= 0 looking in.
    """
    best_t = None

    # Left wall (x = 0)
    if dx < -1e-6:
        t = (0.0 - ox) / dx
        if t > 0:
            y = oy + t * dy
            if 0.0 <= y <= field_h:
                best_t = t if best_t is None else min(best_t, t)

    # Right wall (x = field_w)
    if dx > 1e-6:
        t = (field_w - ox) / dx
        if t > 0:
            y = oy + t * dy
            if 0.0 <= y <= field_h:
                best_t = t if best_t is None else min(best_t, t)

    # Far wall (y = field_h)
    if dy > 1e-6:
        t = (field_h - oy) / dy
        if t > 0:
            x = ox + t * dx
            if 0.0 <= x <= field_w:
                best_t = t if best_t is None else min(best_t, t)

    # Near wall (y = 0)
    if dy < -1e-6 and oy >= 0:
        t = (0.0 - oy) / dy
        if t > 0:
            x = ox + t * dx
            if 0.0 <= x <= field_w:
                best_t = t if best_t is None else min(best_t, t)

    return best_t


def ray_circle_intersection(ox, oy, dx, dy, cx, cy, radius):
    """
    Compute intersection distance t > 0 from (ox, oy) along unit direction (dx, dy)
    to a 2D circle with center (cx, cy) and radius.
    Equation: |(ox + t*dx - cx, oy + t*dy - cy)|^2 = radius^2.
    Returns closest positive t to circle surface or None.
    """
    rx = ox - cx
    ry = oy - cy

    # Coefficients for t^2 + 2*b*t + c = 0 (assuming dx^2 + dy^2 == 1)
    b = rx * dx + ry * dy
    c = rx * rx + ry * ry - radius * radius

    discr = b * b - c
    if discr < 0:
        return None

    sqrt_discr = math.sqrt(discr)
    t1 = -b - sqrt_discr
    t2 = -b + sqrt_discr

    if t1 > 0:
        return t1
    if t2 > 0:
        return t2
    return None


def simulate_scan(lidar_x, lidar_y, lidar_yaw, angle_sign,
                  angle_min, angle_max, num_beams,
                  field_w, field_h,
                  beacons=(),
                  range_min=0.15, range_max=4.0,
                  noise_sigma=0.0):
    """
    Simulate a full 2D laser scan from a fixed balise mount.
    Parameters:
      lidar_x, lidar_y, lidar_yaw: pose in map frame (meters, radians)
      angle_sign: -1.0 or 1.0 (scan orientation relative to yaw)
      angle_min, angle_max: angular span in lidar sensor frame (radians)
      num_beams: beam count (e.g. 720)
      field_w, field_h: field size in meters (e.g. 3.0, 2.0)
      beacons: sequence of (cx, cy, radius) obstacles
      range_min, range_max: sensor range limits
      noise_sigma: Gaussian measurement noise std dev (meters)

    Returns:
      ranges: list of float range measurements of length num_beams
    """
    angle_inc = (angle_max - angle_min) / float(num_beams)
    ranges = []

    for i in range(num_beams):
        theta = angle_min + i * angle_inc
        # Map frame ray direction angle
        phi = angle_sign * theta + lidar_yaw
        dx = math.cos(phi)
        dy = math.sin(phi)

        closest_t = range_max

        # 1. Check field walls
        t_wall = ray_table_boundary(lidar_x, lidar_y, dx, dy, field_w, field_h)
        if t_wall is not None and t_wall < closest_t:
            closest_t = t_wall

        # 2. Check circular obstacles/beacons
        for (bx, by, brad) in beacons:
            t_beacon = ray_circle_intersection(lidar_x, lidar_y, dx, dy, bx, by, brad)
            if t_beacon is not None and t_beacon < closest_t:
                closest_t = t_beacon

        # 3. Add noise and clamp
        if closest_t < range_max:
            if noise_sigma > 0.0:
                closest_t += random.gauss(0.0, noise_sigma)
            closest_t = max(range_min, min(range_max, closest_t))
        else:
            closest_t = float('inf')

        ranges.append(closest_t)

    return ranges
