"""
test_lidar_sim.py — Tests for pure Python lidar simulation and pipeline integration.
"""
import math
import sys
import os
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.lidar_sim import (
    ray_table_boundary, ray_circle_intersection, simulate_scan
)
from Lidar_Euro.core.beacon import (
    build_wall_mask, cluster_scan, filter_beacon, push_and_transform
)


class TestLidarSim:
    def test_ray_table_hit(self):
        # Ray from (1.0, 1.0) pointing +X (+dx) in a 3.0 x 2.0 table
        t = ray_table_boundary(1.0, 1.0, 1.0, 0.0, 3.0, 2.0)
        assert t is not None
        assert abs(t - 2.0) < 1e-6

    def test_ray_circle_hit(self):
        # Ray from origin along +X, circle at (2.0, 0.0) radius 0.5
        t = ray_circle_intersection(0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 0.5)
        assert t is not None
        assert abs(t - 1.5) < 1e-6  # touches front surface at 1.5

    def test_ray_circle_miss(self):
        # Ray along +X, circle at (2.0, 2.0) radius 0.5
        t = ray_circle_intersection(0.0, 0.0, 1.0, 0.0, 2.0, 2.0, 0.5)
        assert t is None

    def test_scan_generates_correct_length(self):
        ranges = simulate_scan(
            cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN,
            -math.pi, math.pi, 720,
            cfg.FIELD_W, cfg.FIELD_H,
            beacons=[(1.5, 1.0, cfg.BEACON_RADIUS)]
        )
        assert len(ranges) == 720
        assert all(r > 0 for r in ranges)

    def test_beacon_detection_integration(self):
        # Place adversary beacon at (1.2, 0.8)
        opp_x, opp_y = 1.2, 0.8
        num_beams = 720
        angle_min = -math.pi
        angle_max = math.pi
        angle_inc = (angle_max - angle_min) / float(num_beams)

        ranges = simulate_scan(
            cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN,
            angle_min, angle_max, num_beams,
            cfg.FIELD_W, cfg.FIELD_H,
            beacons=[(opp_x, opp_y, cfg.BEACON_RADIUS)],
            noise_sigma=0.0
        )

        wall_mask = build_wall_mask(
            angle_min, angle_inc, num_beams,
            cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN,
            cfg.FIELD_W, cfg.FIELD_H, cfg.WALL_MASK_MARGIN
        )

        clusters = cluster_scan(
            ranges, angle_min, angle_inc,
            cfg.MIN_RANGE, cfg.MAX_RANGE, cfg.CLUSTER_GAP,
            cfg.MAX_INDEX_GAP, wall_mask
        )

        detected = []
        for cl in clusters:
            result = filter_beacon(cl, cfg.MIN_POINTS, cfg.MIN_CHORD, cfg.MAX_CHORD)
            if result is None:
                continue
            r_mean, theta_mean, chord_w = result
            mx, my = push_and_transform(
                r_mean, theta_mean, cfg.BEACON_RADIUS,
                cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN
            )
            detected.append((mx, my))

        assert len(detected) == 1
        est_x, est_y = detected[0]
        # Position error should be within a couple cm
        assert math.hypot(est_x - opp_x, est_y - opp_y) < 0.03
