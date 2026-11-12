"""
safety_node.py — ROS 2 node: /opponent/track + STM32 states → /safety/speed_limit at 50 Hz.
Thin wrapper around core/safety.py compute_speed_limit.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32, Float64MultiArray

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.safety import compute_speed_limit


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_node')

        # Cached latest values from STM32
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.v_act = 0.0
        self.omega_act = 0.0
        self.v_cmd = 0.0
        self.goal_x = 0.0
        self.goal_y = 0.0

        # Cached latest track
        self.opp_x = 0.0
        self.opp_y = 0.0
        self.opp_vx = 0.0
        self.opp_vy = 0.0
        self.opp_sigma = cfg.SIGMA_MEAS
        self.opp_valid = False
        self.track_stamp = 0.0

        # Previous speed limit for rate limiting
        self.prev_limit = cfg.V_MAX
        self.last_tick = self._now()

        # Subscribers
        self.create_subscription(Float64MultiArray, '/opponent/track', self._on_track, 10)
        self.create_subscription(Vector3, '/robot_pose_raw', self._on_pose, 10)
        self.create_subscription(Vector3, '/robot_vel_raw', self._on_vel, 10)
        self.create_subscription(Vector3, '/robot_cmd_vel_raw', self._on_cmd_vel, 10)
        self.create_subscription(Vector3, '/robot_target_raw', self._on_target, 10)
        self.create_subscription(Float32, '/safety/margin_set', self._on_margin_set, 10)

        # Publisher
        self.pub_limit = self.create_publisher(Float32, '/safety/speed_limit', 10)

        # 50 Hz timer
        self.timer = self.create_timer(1.0 / 50.0, self._on_timer)

        self.get_logger().info('safety_node ready')

    def _now(self):
        t = self.get_clock().now().nanoseconds
        return t * 1e-9

    # ── Subscriber callbacks: just cache latest values ──

    def _on_track(self, msg):
        if len(msg.data) < 7:
            return
        self.track_stamp = msg.data[0]
        self.opp_x = msg.data[1]
        self.opp_y = msg.data[2]
        self.opp_vx = msg.data[3]
        self.opp_vy = msg.data[4]
        self.opp_sigma = msg.data[5]
        self.opp_valid = msg.data[6] > 0.5

    def _on_pose(self, msg):
        self.robot_x = msg.x
        self.robot_y = msg.y
        self.robot_theta = msg.z

    def _on_vel(self, msg):
        self.v_act = msg.x
        self.omega_act = msg.y

    def _on_cmd_vel(self, msg):
        self.v_cmd = msg.x

    def _on_target(self, msg):
        self.goal_x = msg.x
        self.goal_y = msg.y

    def _on_margin_set(self, msg):
        if msg.data >= 0.0:
            cfg.MARGIN = float(msg.data)

    # ── 50 Hz compute + publish ──

    def _on_timer(self):
        now = self._now()
        dt = now - self.last_tick
        self.last_tick = now
        if dt <= 0.0:
            return

        # Check staleness: track data too old
        track_age = now - self.track_stamp
        valid = self.opp_valid and (track_age < cfg.STALE_TIMEOUT)

        limit = compute_speed_limit(
            self.robot_x, self.robot_y, self.robot_theta,
            self.v_act, self.v_cmd,
            self.goal_x, self.goal_y,
            self.opp_x, self.opp_y, self.opp_vx, self.opp_vy,
            self.opp_sigma, valid, cfg,
            self.prev_limit, dt)

        self.prev_limit = limit

        msg = Float32()
        msg.data = float(limit)
        self.pub_limit.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
