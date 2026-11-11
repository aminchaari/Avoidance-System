#!/usr/bin/env python3
"""
test_core.py
Unit tests for all pure-Python core modules (no ROS needed).
Run with: python -m pytest test/test_core.py -v
"""
import math
import sys
import os
import pytest

# Add package root so imports work without colcon install
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.geometry import wrap_angle, box_sdf, lidar_to_map
from Lidar_Euro.core.beacon import cluster_scan, filter_beacon, push_and_transform
from Lidar_Euro.core.tracker import AlphaBetaTracker
from Lidar_Euro.core.safety import braking_distance, slide_position, compute_speed_limit


# ---------- geometry tests ----------

class TestGeometry:
    def test_wrap_angle_positive(self):
        assert abs(wrap_angle(3 * math.pi) - math.pi) < 1e-9

    def test_wrap_angle_negative(self):
        assert abs(wrap_angle(-3 * math.pi) - (-math.pi)) < 1e-9

    def test_wrap_angle_zero(self):
        assert abs(wrap_angle(0.0)) < 1e-9

    def test_box_sdf_outside(self):
        # Point 1m away from a 0.3x0.3 box centered at origin
        d = box_sdf(1.0, 0.0, 0.15, 0.15)
        assert d > 0, "point outside box should have positive SDF"
        assert abs(d - 0.85) < 1e-9

    def test_box_sdf_inside(self):
        d = box_sdf(0.0, 0.0, 0.15, 0.15)
        assert d < 0, "point inside box should have negative SDF"

    def test_box_sdf_edge(self):
        d = box_sdf(0.15, 0.0, 0.15, 0.15)
        assert abs(d) < 1e-9, "point on edge should have ~zero SDF"

    def test_box_sdf_corner(self):
        # Point at (1, 1), box half-extents (0.15, 0.15)
        d = box_sdf(1.0, 1.0, 0.15, 0.15)
        expected = math.hypot(0.85, 0.85)
        assert abs(d - expected) < 1e-9

    def test_lidar_to_map(self):
        # Lidar at origin, yaw=0, angle_sign=1, r=1, theta=0 -> (1, 0)
        mx, my = lidar_to_map(1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        assert abs(mx - 1.0) < 1e-9
        assert abs(my - 0.0) < 1e-9


# ---------- beacon tests ----------

class TestBeacon:
    def _make_scan(self, r_values, angle_min=0.0, angle_inc=0.01):
        """Helper to create fake scan data for cluster_scan."""
        return r_values, angle_min, angle_inc

    def test_cluster_scan_single_cluster(self):
        # 20 beams at 0.5m, rest at inf
        ranges = [float('inf')] * 100
        for i in range(40, 60):
            ranges[i] = 0.50
        clusters = cluster_scan(
            ranges, 0.0, math.radians(1.0),
            0.1, 2.0, 0.10)
        assert len(clusters) >= 1
        assert len(clusters[0]) == 20

    def test_filter_beacon_too_few_points(self):
        cluster = [(0.5, 0.0, 0.5, 0.0)] * 3  # only 3 points
        result = filter_beacon(cluster, 7, 0.05, 0.15)
        assert result is None

    def test_filter_beacon_valid(self):
        # Simulate 10 points on a 7cm-wide beacon at ~0.5m
        points = []
        for i in range(10):
            a = math.radians(-2.0 + i * 0.4)
            r = 0.5
            points.append((r, a, r * math.cos(a), r * math.sin(a)))
        result = filter_beacon(points, 7, 0.03, 0.20)
        assert result is not None
        r_mean, theta_mean, chord_w = result
        assert 0.03 < chord_w < 0.20

    def test_push_and_transform(self):
        mx, my = push_and_transform(
            1.0, 0.0, 0.035,
            0.0, 0.0, 0.0, 1.0)
        # Should push outward: r becomes 1.035 at theta=0
        assert abs(mx - 1.035) < 1e-6
        assert abs(my) < 1e-6


# ---------- tracker tests ----------

class TestTracker:
    def test_initial_state_invalid(self):
        t = AlphaBetaTracker(cfg)
        state = t.get_state(0.0)
        assert state[6] == 0.0, "tracker should start invalid"

    def test_first_update_sets_position(self):
        t = AlphaBetaTracker(cfg)
        t.update(1.0, 2.0, 0.0)
        state = t.get_state(0.0)
        assert abs(state[1] - 1.0) < 1e-6
        assert abs(state[2] - 2.0) < 1e-6
        assert state[6] == 1.0

    def test_predict_moves_state(self):
        t = AlphaBetaTracker(cfg)
        t.update(1.0, 0.0, 0.0)
        # Set velocity manually
        t.vx = 1.0
        t.vy = 0.0
        t.predict(0.1)
        assert t.x > 1.0, "predict should advance x"

    def test_timeout_kills_track(self):
        t = AlphaBetaTracker(cfg)
        t.update(1.0, 1.0, 0.0)
        assert t.valid
        t.check_timeout(10.0)  # 10 seconds later
        assert not t.valid

    def test_gate_rejects_far_measurement(self):
        t = AlphaBetaTracker(cfg)
        t.update(0.0, 0.0, 0.0)
        # Point 5m away should be rejected
        assert not t.gate(5.0, 5.0, 0.1)

    def test_gate_accepts_close_measurement(self):
        t = AlphaBetaTracker(cfg)
        t.update(0.0, 0.0, 0.0)
        assert t.gate(0.05, 0.05, 0.1)


# ---------- safety tests ----------

class TestSafety:
    def test_braking_distance_formula(self):
        # d = v*T_lat + v^2/(2*a_brake)
        # v=1.0, T_lat=0.08, a_brake=1.5 -> 0.08 + 1.0/3.0 = 0.4133...
        d = braking_distance(1.0, 0.08, 1.5)
        expected = 1.0 * 0.08 + 1.0 ** 2 / (2 * 1.5)
        assert abs(d - expected) < 1e-9

    def test_braking_distance_zero_speed(self):
        assert braking_distance(0.0, 0.08, 1.5) == 0.0

    def test_slide_position_in_latency(self):
        # During latency phase, slide = v * tau
        d = slide_position(1.0, 0.04, 0.08, 1.5)
        assert abs(d - 0.04) < 1e-9

    def test_slide_position_after_latency(self):
        # tau = 0.18, T_lat = 0.08, u = 0.10
        # slide = v*T_lat + v*u - 0.5*a*u^2 = 0.08 + 0.10 - 0.0075 = 0.1725
        d = slide_position(1.0, 0.18, 0.08, 1.5)
        u = 0.10
        expected = 1.0 * 0.08 + 1.0 * u - 0.5 * 1.5 * u * u
        assert abs(d - expected) < 1e-9

    def test_verification_formula(self):
        """Plan verification: d=0.5m, a=1.5, T_lat=0.08 -> v_max ~ 1.11 m/s"""
        # v*0.08 + v^2/3.0 = 0.5
        # v^2/3 + 0.08v - 0.5 = 0
        # v = (-0.08 + sqrt(0.0064 + 4/3 * 0.5)) / (2/3)
        disc = 0.08 ** 2 + 4.0 * (1.0 / 3.0) * 0.5
        v_max = (-0.08 + math.sqrt(disc)) / (2.0 / 3.0)
        assert abs(v_max - 1.11) < 0.01, f"expected ~1.11, got {v_max}"

        # Confirm: braking_distance at that speed ~ 0.5m
        d = braking_distance(v_max, 0.08, 1.5)
        assert abs(d - 0.5) < 0.01

    def test_goal_clamping(self):
        """Obstacle behind goal should not restrict speed."""
        # Robot at origin, heading +x, goal at (0.3, 0), opponent at (2.0, 0)
        # Opponent is far beyond goal, travel clamped to D_goal=0.3
        limit = compute_speed_limit(
            robot_x=0.0, robot_y=0.0, robot_theta=0.0,
            v_act=0.0, v_cmd=cfg.V_MAX,
            goal_x=0.3, goal_y=0.0,
            opp_x=2.0, opp_y=0.0, opp_vx=0.0, opp_vy=0.0,
            sigma=0.03, valid=True,
            cfg=cfg, prev_limit=cfg.V_MAX, dt=0.02)
        assert limit > 0.1, f"goal clamping should allow movement, got {limit}"

    def test_stale_returns_stale_limit(self):
        limit = compute_speed_limit(
            robot_x=0.0, robot_y=0.0, robot_theta=0.0,
            v_act=0.0, v_cmd=0.3,
            goal_x=1.0, goal_y=0.0,
            opp_x=0.5, opp_y=0.0, opp_vx=0.0, opp_vy=0.0,
            sigma=0.03, valid=False,
            cfg=cfg, prev_limit=cfg.V_MAX, dt=0.02)
        assert abs(limit - cfg.STALE_LIMIT) < 1e-6


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
