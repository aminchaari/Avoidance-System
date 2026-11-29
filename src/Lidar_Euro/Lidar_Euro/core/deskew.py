"""
deskew.py — Scan deskewing and Cartesian clustering for robot-mounted 2D lidar.
Pure Python, no ROS. Operates on raw range arrays.
"""
import math


def deskew_scan(ranges, angle_min, angle_inc, scan_duration,
                v_linear, omega, min_range, max_range):
    """
    Correct each beam for robot motion during the scan.
    Returns list of (r, theta, x, y) in the end-of-scan lidar frame.

    v_linear      : robot forward speed (m/s)
    omega         : robot yaw rate (rad/s)
    scan_duration : total scan time (s), e.g. 1 / 6.7
    """
    n = len(ranges)
    if n == 0:
        return []

    points = []
    for i, r in enumerate(ranges):
        if not (min_range < r < max_range) or math.isnan(r) or math.isinf(r):
            continue

        # Time before end of scan when beam i fired
        dt = scan_duration * (1.0 - float(i) / float(n))
        dx = v_linear * dt
        dtheta = omega * dt

        angle = angle_min + i * angle_inc
        bx = r * math.cos(angle)
        by = r * math.sin(angle)

        # Rotate and translate into end-of-scan frame
        c = math.cos(dtheta)
        s = math.sin(dtheta)
        x = c * bx - s * by + dx
        y = s * bx + c * by

        r_corr = math.hypot(x, y)
        theta_corr = math.atan2(y, x)
        points.append((r_corr, theta_corr, x, y))

    return points


def cluster_points(points, cluster_gap):
    """
    Group deskewed (r, theta, x, y) points into spatial clusters.
    Returns list of clusters; each cluster = [(r, theta, x, y), ...].
    """
    if not points:
        return []

    clusters = []
    current = [points[0]]
    last_x = points[0][2]
    last_y = points[0][3]

    for pt in points[1:]:
        x, y = pt[2], pt[3]
        if math.hypot(x - last_x, y - last_y) > cluster_gap:
            clusters.append(current)
            current = []
        current.append(pt)
        last_x = x
        last_y = y

    if current:
        clusters.append(current)

    return clusters
