"""
beacon.py — Beacon detection logic: wall masking, scan clustering, chord filter, outward push.
Pure Python, no ROS. Operates on raw range arrays.
"""
import math
from Lidar_Euro.core.geometry import lidar_to_map


def build_wall_mask(angle_min, angle_inc, num_beams,
                    lx, ly, lyaw, angle_sign,
                    field_w, field_h, margin=0.05):
    """
    Pre-compute beam indices that point away from or outside the field.
    A beam is masked if its ray does not enter the table interior [margin, field_w-margin] x [margin, field_h-margin].
    Returns frozenset of masked beam indices.
    """
    mask = set()
    for i in range(num_beams):
        theta = angle_min + i * angle_inc
        phi = angle_sign * theta + lyaw
        dx = math.cos(phi)
        dy = math.sin(phi)

        # Lidar is mounted at balise at y <= 0 looking into field y in [0, field_h]
        # Ray must have positive component towards field to enter
        if dy <= 1e-6:
            mask.add(i)
            continue

        # Distance to enter field y = margin
        t_entry = (margin - ly) / dy
        x_entry = lx + t_entry * dx
        if not (margin <= x_entry <= field_w - margin):
            mask.add(i)

    return frozenset(mask)


def cluster_scan(ranges, angle_min, angle_inc,
                 min_range, max_range, cluster_gap,
                 max_index_gap=3, wall_mask=frozenset()):
    """
    Group valid beams into spatial clusters.
    Returns list of clusters; each cluster = [(r, angle, x_lidar, y_lidar), ...].
    """
    clusters = []
    current = []
    last_i = -100
    last_x = 0.0
    last_y = 0.0

    for i in range(len(ranges)):
        r = ranges[i]

        # Skip invalid, out-of-range, or wall-masked beams
        if not (min_range < r < max_range):
            continue
        if i in wall_mask:
            continue

        theta = angle_min + i * angle_inc
        x = r * math.cos(theta)
        y = r * math.sin(theta)

        # Check spatial + index continuity
        idx_ok = (i - last_i) <= max_index_gap
        dist_ok = idx_ok and math.hypot(x - last_x, y - last_y) <= cluster_gap

        # Break cluster if gap too large
        if current and not dist_ok:
            clusters.append(current)
            current = []

        current.append((r, theta, x, y))
        last_i = i
        last_x = x
        last_y = y

    if current:
        clusters.append(current)

    return clusters


def filter_beacon(cluster, min_points, min_chord, max_chord):
    """
    Check if a cluster matches beacon geometry.
    Chord width W = 2 * r_mean * sin(delta_theta / 2).
    Returns (r_mean, theta_mean, chord_w) or None if rejected.
    """
    n = len(cluster)
    if n < min_points:
        return None

    r_sum = 0.0
    theta_sum = 0.0
    for r, theta, x, y in cluster:
        r_sum += r
        theta_sum += theta

    r_mean = r_sum / n
    theta_mean = theta_sum / n
    delta_theta = abs(cluster[-1][1] - cluster[0][1])

    chord_w = 2.0 * r_mean * math.sin(delta_theta / 2.0)

    if chord_w < min_chord or chord_w > max_chord:
        return None

    return r_mean, theta_mean, chord_w


def push_and_transform(r, theta, beacon_radius, lx, ly, lyaw, angle_sign):
    """
    Push cluster center outward by beacon_radius (front-surface → cylinder center),
    then transform to map frame.
    Returns (map_x, map_y).
    """
    r_pushed = r + beacon_radius
    return lidar_to_map(r_pushed, theta, lx, ly, lyaw, angle_sign)
