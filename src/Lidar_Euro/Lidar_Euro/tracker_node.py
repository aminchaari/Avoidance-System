"""
tracker_node.py — ROS 2 node: /opponent/position → /opponent/track at 50 Hz predict, 10 Hz update.
Thin wrapper around core/tracker.py AlphaBetaTracker.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float64MultiArray

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.tracker import AlphaBetaTracker


class TrackerNode(Node):

    def __init__(self):
        super().__init__('tracker_node')
        self.tracker = AlphaBetaTracker(cfg)

        self.sub_pos = self.create_subscription(
            Vector3, '/opponent/position', self._on_detection, 10)

        self.pub_track = self.create_publisher(Float64MultiArray, '/opponent/track', 10)

        # 50 Hz predict + publish timer
        self.timer = self.create_timer(1.0 / 50.0, self._on_timer)
        self.last_tick = self._now()

        self.get_logger().info('tracker_node ready')

    def _now(self):
        """Current ROS time as float seconds."""
        t = self.get_clock().now().nanoseconds
        return t * 1e-9

    def _on_detection(self, msg):
        """New beacon detection arrived (~10 Hz)."""
        stamp = self._now()

        if not self.tracker.valid:
            # First or re-acquired: initialize directly
            self.tracker.update(msg.x, msg.y, stamp)
            return

        # Gate check
        if self.tracker.gate(msg.x, msg.y, stamp):
            self.tracker.update(msg.x, msg.y, stamp)

    def _on_timer(self):
        """50 Hz: predict, check timeout, publish state."""
        now = self._now()
        dt = now - self.last_tick
        self.last_tick = now

        if dt > 0.0:
            self.tracker.predict(dt)

        self.tracker.check_timeout(now)

        state = self.tracker.get_state(now)
        msg = Float64MultiArray()
        msg.data = state
        self.pub_track.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
