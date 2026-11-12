"""
stm32_mimic_node.py — Simulates Eurobot differential drive robot and STM32 motion controller.
Publishes /robot_pose_raw, /robot_vel_raw, /robot_cmd_vel_raw, /robot_target_raw at 50 Hz.
Executes user waypoint sequences with trapezoidal profile, strictly clamped by /safety/speed_limit.
Ditchable bench simulation: drop when real STM32 hardware is connected.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3, PoseArray
from std_msgs.msg import Float32, Bool

from Lidar_Euro.core import config as cfg


class STM32MimicNode(Node):
    def __init__(self):
        super().__init__('stm32_mimic_node')

        # Robot kinematic state: centered in yellow start square
        self.start_x = 0.25
        self.start_y = 1.00
        self.start_theta = 0.0

        self.x = self.start_x
        self.y = self.start_y
        self.theta = self.start_theta
        self.v_act = 0.0
        self.v_cmd = 0.0

        # Dynamics
        self.v_max = cfg.V_MAX
        self.a_accel = 1.5
        self.a_decel = 1.5
        self.a_brake = cfg.A_BRAKE

        # Waypoints and mission
        self.waypoints = []
        self.current_wp_idx = 0
        self.running = False
        self.speed_limit = 1.0

        # Subscriptions
        self.create_subscription(PoseArray, '/mission/waypoints', self._on_waypoints, 10)
        self.create_subscription(Bool, '/mission/start', self._on_start, 10)
        self.create_subscription(Bool, '/mission/reset', self._on_reset, 10)
        self.create_subscription(Float32, '/safety/speed_limit', self._on_speed_limit, 10)

        # 50 Hz Publishers matching STM32 contract
        self.pub_pose = self.create_publisher(Vector3, '/robot_pose_raw', 10)
        self.pub_vel = self.create_publisher(Vector3, '/robot_vel_raw', 10)
        self.pub_cmd_vel = self.create_publisher(Vector3, '/robot_cmd_vel_raw', 10)
        self.pub_target = self.create_publisher(Vector3, '/robot_target_raw', 10)

        # 50 Hz simulation loop
        self.timer = self.create_timer(1.0 / 50.0, self._sim_tick)
        self.last_tick = self.get_clock().now().nanoseconds * 1e-9

        self.get_logger().info('stm32_mimic_node ready. Robot initialized at (0.4, 1.0). 50 Hz state active.')

    def _on_waypoints(self, msg: PoseArray):
        self.waypoints = [{'x': p.position.x, 'y': p.position.y} for p in msg.poses]
        self.current_wp_idx = 0
        self.get_logger().info(f'Received {len(self.waypoints)} waypoints.')

    def _on_start(self, msg: Bool):
        self.running = bool(msg.data)
        self.get_logger().info(f'STM32 motion running={self.running}')

    def _on_reset(self, msg: Bool):
        if msg.data:
            self.running = False
            self.x = self.start_x
            self.y = self.start_y
            self.theta = self.start_theta
            self.v_act = 0.0
            self.v_cmd = 0.0
            self.current_wp_idx = 0
            self.get_logger().info('STM32 reset to start position (0.25, 1.00)')

    def _on_speed_limit(self, msg: Float32):
        self.speed_limit = float(msg.data)

    def _sim_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = now - self.last_tick
        self.last_tick = now
        if dt <= 0.0 or dt > 0.2:
            return

        # Target point
        if self.waypoints and self.current_wp_idx < len(self.waypoints):
            tgt = self.waypoints[self.current_wp_idx]
        else:
            tgt = {'x': self.x, 'y': self.y}

        dx = tgt['x'] - self.x
        dy = tgt['y'] - self.y
        dist_to_goal = math.hypot(dx, dy)

        if self.running and self.waypoints and dist_to_goal > 0.03:
            # Heading control
            target_heading = math.atan2(dy, dx)
            heading_diff = math.atan2(math.sin(target_heading - self.theta),
                                      math.cos(target_heading - self.theta))

            self.theta += math.copysign(min(abs(heading_diff), 4.0 * dt), heading_diff)

            # Trapezoidal profile calculation
            d_decel = (self.v_act ** 2) / (2.0 * self.a_decel)
            if dist_to_goal <= d_decel:
                v_target = math.sqrt(2.0 * self.a_decel * dist_to_goal)
            else:
                v_target = min(self.v_max, self.v_act + self.a_accel * dt)

            # Slow down forward velocity if still turning towards target
            if abs(heading_diff) > 0.5:
                v_target *= max(0.1, math.cos(heading_diff))

            self.v_cmd = v_target

            # Apply safety speed limit
            allowed_v = min(v_target, self.speed_limit)
            if allowed_v < self.v_act:
                self.v_act = max(0.0, self.v_act - self.a_brake * dt)
            else:
                self.v_act = min(allowed_v, self.v_act + self.a_accel * dt)

            self.x += self.v_act * math.cos(self.theta) * dt
            self.y += self.v_act * math.sin(self.theta) * dt

        elif self.running and self.waypoints and dist_to_goal <= 0.03:
            # Reached current waypoint
            self.v_act = 0.0
            self.v_cmd = 0.0
            if self.current_wp_idx < len(self.waypoints) - 1:
                self.current_wp_idx += 1
            else:
                self.running = False
                self.get_logger().info('All waypoints completed.')
        else:
            # Stopped or braking
            self.v_act = max(0.0, self.v_act - self.a_brake * dt)
            self.v_cmd = 0.0

        # Publish 50 Hz STM32 topics
        p_msg = Vector3(x=float(self.x), y=float(self.y), z=float(self.theta))
        self.pub_pose.publish(p_msg)

        v_msg = Vector3(x=float(self.v_act), y=0.0, z=0.0)
        self.pub_vel.publish(v_msg)

        cv_msg = Vector3(x=float(self.v_cmd), y=0.0, z=0.0)
        self.pub_cmd_vel.publish(cv_msg)

        tg_msg = Vector3(x=float(tgt['x']), y=float(tgt['y']), z=0.0)
        self.pub_target.publish(tg_msg)


def main(args=None):
    rclpy.init(args=args)
    node = STM32MimicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
