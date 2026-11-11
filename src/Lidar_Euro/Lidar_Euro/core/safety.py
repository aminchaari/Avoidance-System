"""
safety.py — Forward braking sweep and speed limit computation.
Pure Python, no ROS. Evaluates whether the robot can safely travel at each candidate speed.
"""
import math
from Lidar_Euro.core.geometry import box_sdf


def braking_distance(v, T_lat, a_brake):
    """Total stopping distance: coast during latency + decelerate to zero."""
    return v * T_lat + v * v / (2.0 * a_brake)


def slide_position(v, tau, T_lat, a_brake):
    """
    Distance traveled at time tau during an emergency stop.
    Phase 1 (tau <= T_lat): constant speed coast.
    Phase 2 (tau > T_lat): decelerating.
    """
    if tau <= T_lat:
        return v * tau
    u = tau - T_lat
    return v * T_lat + v * u - 0.5 * a_brake * u * u


def compute_speed_limit(robot_x, robot_y, robot_theta,
                        v_act, v_cmd,
                        goal_x, goal_y,
                        opp_x, opp_y, opp_vx, opp_vy,
                        sigma, valid, cfg, prev_limit, dt):
    """
    Sweep candidate speeds and braking trajectories.
    Returns the highest safe speed limit, rate-limited on the rise side.
    """
    # Stale or invalid track: fallback
    if not valid:
        return cfg.STALE_LIMIT

    # Distance to goal (clamps braking sweep — enemy behind goal is irrelevant)
    d_goal = math.hypot(goal_x - robot_x, goal_y - robot_y)

    cos_th = math.cos(robot_theta)
    sin_th = math.sin(robot_theta)

    v_top = max(cfg.V_MAX, abs(v_cmd))
    best = 0.0

    # Sweep from highest candidate speed down to 0
    v_cand = v_top
    while v_cand >= -1e-9:
        v_test = max(v_cand, abs(v_act))
        t_stop = cfg.T_LAT + v_test / cfg.A_BRAKE
        safe = True

        # Sweep time steps through the braking trajectory
        tau = 0.0
        while tau <= t_stop + 1e-9:
            # Robot position along heading
            travel = slide_position(v_test, tau, cfg.T_LAT, cfg.A_BRAKE)
            travel = min(travel, d_goal)  # goal clamping
            rx = robot_x + travel * cos_th
            ry = robot_y + travel * sin_th

            # Opponent predicted position
            ox = opp_x + opp_vx * tau
            oy = opp_y + opp_vy * tau

            # Transform opponent to robot-local frame (robot at rx,ry heading robot_theta)
            dx = ox - rx
            dy = oy - ry
            local_x = dx * cos_th + dy * sin_th
            local_y = -dx * sin_th + dy * cos_th

            # Box SDF check
            dist = box_sdf(local_x, local_y, cfg.ROBOT_HALF_W, cfg.ROBOT_HALF_H)

            # Uncertainty grows with prediction time
            sigma_tau = sigma + 0.5 * cfg.A_UNC * tau * tau
            clearance = cfg.BEACON_RADIUS + 2.0 * sigma_tau + cfg.MARGIN

            if dist < clearance:
                safe = False
                break

            tau += cfg.TIME_STEP

        if safe:
            best = v_cand
            break  # highest safe speed found

        v_cand -= cfg.SPEED_STEP

    # Rate-of-rise limit: drop instantly, rise slowly
    if best > prev_limit:
        best = min(best, prev_limit + cfg.RISE_RATE * dt)

    return max(best, 0.0)
