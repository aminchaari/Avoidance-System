"""
lidar_mimic_node.py — Simulates Eurobot 10 Hz balise Lidar and autonomous adversary robot.
Publishes /scan (sensor_msgs/LaserScan) at 10 Hz with sensor_data QoS.
Adversary starts centered in the blue square (2.75, 1.00).
Moves autonomously between random safe waypoints with a trapezoidal speed profile (up to 1.2 m/s).
Ditchable bench simulation: drop when real Lidar hardware is connected.
"""
import math
import random
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.lidar_sim import simulate_scan


class LidarMimicNode(Node):
    def __init__(self):
        super().__init__('lidar_mimic_node')

        # Adversary kinematic start state: center of blue start square
        self.opp_start_x = 2.75
        self.opp_start_y = 1.00
        self.opp_start_theta = math.pi

        self.opp_x = self.opp_start_x
        self.opp_y = self.opp_start_y
        self.opp_theta = self.opp_start_theta
        self.opp_v = 0.0

        # Dynamics
        self.opp_v_max = 1.2        # m/s
        self.opp_accel = 1.5        # m/s²
        self.opp_decel = 1.5        # m/s²

        # Target waypoint for wandering
        self.opp_target_x = self.opp_start_x
        self.opp_target_y = self.opp_start_y
        self.running = False

        # Subscriptions
        self.create_subscription(Bool, '/mission/start', self._on_start, 10)
        self.create_subscription(Bool, '/mission/reset', self._on_reset, 10)
        self.create_subscription(Float32, '/simulator/opp_max_speed', self._on_speed_set, 10)

        # 10 Hz Lidar Publisher with sensor_data QoS matching beacon_detection_node
        self.pub_scan = self.create_publisher(LaserScan, '/ld19_scan', qos_profile_sensor_data)

        # Simulation loop at 50 Hz, scan published at 10 Hz (every 5 ticks)
        self.sim_timer = self.create_timer(1.0 / 50.0, self._sim_tick)
        self.last_time = self.get_clock().now().nanoseconds * 1e-9
        self.tick_count = 0

        self.get_logger().info('lidar_mimic_node ready. Adversary initialized at (2.75, 1.00). 10 Hz /scan active.')

    def _on_start(self, msg: Bool):
        self.running = bool(msg.data)
        if self.running:
            self._pick_new_target()
        self.get_logger().info(f'Adversary running={self.running}')

    def _on_reset(self, msg: Bool):
        if msg.data:
            self.running = False
            self.opp_x = self.opp_start_x
            self.opp_y = self.opp_start_y
            self.opp_theta = self.opp_start_theta
            self.opp_v = 0.0
            self.opp_target_x = self.opp_start_x
            self.opp_target_y = self.opp_start_y
            self.get_logger().info('Adversary reset to start position (2.75, 1.00)')

    def _on_speed_set(self, msg: Float32):
        self.opp_v_max = max(0.1, float(msg.data))
        self.get_logger().info(f'Adversary max speed set to {self.opp_v_max:.2f} m/s')

    def _pick_new_target(self):
        # Pick random target safely inside field (margin 0.5m from outer boundaries)
        self.opp_target_x = random.uniform(0.5, cfg.FIELD_W - 0.5)
        self.opp_target_y = random.uniform(0.5, cfg.FIELD_H - 0.5)

    def _sim_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = now - self.last_time
        self.last_time = now
        if dt <= 0.0 or dt > 0.2:
            return

        # 1. Update adversary autonomous motion
        if self.running:
            dx = self.opp_target_x - self.opp_x
            dy = self.opp_target_y - self.opp_y
            dist = math.hypot(dx, dy)

            if dist < 0.10:
                self._pick_new_target()
                dx = self.opp_target_x - self.opp_x
                dy = self.opp_target_y - self.opp_y
                dist = math.hypot(dx, dy)

            # Heading control
            target_th = math.atan2(dy, dx)
            diff_th = math.atan2(math.sin(target_th - self.opp_theta),
                                 math.cos(target_th - self.opp_theta))
            self.opp_theta += math.copysign(min(abs(diff_th), 4.0 * dt), diff_th)

            # Trapezoidal speed profile
            d_decel = (self.opp_v ** 2) / (2.0 * self.opp_decel)
            if dist <= d_decel:
                v_wanted = math.sqrt(2.0 * self.opp_decel * dist)
            else:
                v_wanted = min(self.opp_v_max, self.opp_v + self.opp_accel * dt)

            # Turn slowdown
            if abs(diff_th) > 0.5:
                v_wanted *= max(0.2, math.cos(diff_th))

            if v_wanted < self.opp_v:
                self.opp_v = max(0.0, self.opp_v - self.opp_decel * dt)
            else:
                self.opp_v = min(v_wanted, self.opp_v + self.opp_accel * dt)

            self.opp_x += self.opp_v * math.cos(self.opp_theta) * dt
            self.opp_y += self.opp_v * math.sin(self.opp_theta) * dt

            # Keep inside table bounds
            self.opp_x = max(0.3, min(cfg.FIELD_W - 0.3, self.opp_x))
            self.opp_y = max(0.3, min(cfg.FIELD_H - 0.3, self.opp_y))
        else:
            self.opp_v = max(0.0, self.opp_v - self.opp_decel * dt)

        # 2. Publish 10 Hz LaserScan (every 5 ticks at 50 Hz)
        self.tick_count += 1
        if self.tick_count >= 5:
            self.tick_count = 0
            self._publish_scan()

    def _publish_scan(self):
        num_beams = 720
        angle_min = -math.pi
        angle_max = math.pi
        angle_inc = (angle_max - angle_min) / float(num_beams)

        ranges = simulate_scan(
            cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN,
            angle_min, angle_max, num_beams,
            cfg.FIELD_W, cfg.FIELD_H,
            beacons=[(self.opp_x, self.opp_y, cfg.BEACON_RADIUS)],
            range_min=cfg.MIN_RANGE,
            range_max=cfg.MAX_RANGE,
            noise_sigma=0.003
        )

        scan_msg = LaserScan()
        scan_msg.header.stamp = self.get_clock().now().to_msg()
        scan_msg.header.frame_id = 'lidar_link'
        scan_msg.angle_min = angle_min
        scan_msg.angle_max = angle_max
        scan_msg.angle_increment = angle_inc
        scan_msg.time_increment = (1.0 / 10.0) / float(num_beams)
        scan_msg.scan_time = 0.1
        scan_msg.range_min = cfg.MIN_RANGE
        scan_msg.range_max = cfg.MAX_RANGE
        scan_msg.ranges = [float(r) for r in ranges]

        self.pub_scan.publish(scan_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarMimicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
