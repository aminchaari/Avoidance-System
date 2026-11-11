"""
avoidance_node.py — ROS 2 state machine: CLEAR / SLOWING / STOPPED / REPLAN / BLOCKED.
Reads /safety/speed_limit and /opponent/track, publishes /avoidance/status.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float64MultiArray, String

from Lidar_Euro.core import config as cfg


class AvoidanceNode(Node):

    # State names
    CLEAR = 'CLEAR'
    SLOWING = 'SLOWING'
    STOPPED = 'STOPPED'
    REPLAN = 'REPLAN'
    BLOCKED = 'BLOCKED'

    def __init__(self):
        super().__init__('avoidance_node')

        self.state = self.CLEAR
        self.speed_limit = cfg.V_MAX
        self.opp_valid = False
        self.stopped_since = None  # timestamp when STOPPED entered

        self.create_subscription(Float32, '/safety/speed_limit', self._on_limit, 10)
        self.create_subscription(Float64MultiArray, '/opponent/track', self._on_track, 10)

        self.pub_status = self.create_publisher(String, '/avoidance/status', 10)

        # ~10 Hz state machine tick
        self.timer = self.create_timer(0.1, self._tick)

        self.get_logger().info('avoidance_node ready')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_limit(self, msg):
        self.speed_limit = msg.data

    def _on_track(self, msg):
        if len(msg.data) >= 7:
            self.opp_valid = msg.data[6] > 0.5

    def _tick(self):
        now = self._now()
        limit = self.speed_limit
        prev = self.state

        if limit > cfg.STOP_THRESHOLD and limit >= cfg.V_MAX:
            self.state = self.CLEAR
            self.stopped_since = None

        elif limit > cfg.STOP_THRESHOLD:
            self.state = self.SLOWING
            self.stopped_since = None

        elif limit <= cfg.STOP_THRESHOLD:
            if self.state not in (self.STOPPED, self.REPLAN, self.BLOCKED):
                self.state = self.STOPPED
                self.stopped_since = now

            elif self.state == self.STOPPED and self.stopped_since is not None:
                if now - self.stopped_since >= cfg.REPLAN_WAIT:
                    self.state = self.REPLAN

            # REPLAN stays until limit rises or external node sets BLOCKED

        # Log on state change
        if self.state != prev:
            self.get_logger().info(f'{prev} -> {self.state} (limit={limit:.3f})')

        msg = String()
        msg.data = self.state
        self.pub_status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
