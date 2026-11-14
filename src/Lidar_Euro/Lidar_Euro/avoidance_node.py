"""
avoidance_node.py — ROS 2 avoidance status publisher.

Two states:
  CLEAR   (Int32 = 0): robot is free to move — speed_limit is above threshold.
  BLOCKED (Int32 = 1): speed_limit dropped to or below threshold — robot must stop.

Reads  : /safety/speed_limit  (Float32)
         /opponent/track       (Float64MultiArray)
Publishes: /status             (Int32)  — 0 = CLEAR, 1 = BLOCKED

Replanning, path recovery, and all higher-level decisions are handled by an
external package that subscribes to /status.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Float32, Float64MultiArray, Int32
from Lidar_Euro.core import config as cfg


class AvoidanceNode(Node):

    CLEAR   = 0  # robot can move
    BLOCKED = 1  # robot must stop

    def __init__(self):
        super().__init__('avoidance_node')

        self.state = self.CLEAR
        self.opp_valid = False

        self.create_subscription(Float32, '/safety/speed_limit', self._on_limit, 10)
        self.create_subscription(Float64MultiArray, '/opponent/track', self._on_track, 10)

        # Latching QoS: new subscriber gets last state immediately
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_status = self.create_publisher(Int32, '/status', status_qos)

        # Initial edge publish
        self._publish_state()

        self.get_logger().info('avoidance_node ready. Event-based /status: 0=CLEAR 1=BLOCKED')

    def _on_track(self, msg):
        if len(msg.data) >= 7:
            self.opp_valid = msg.data[6] > 0.5

    def _on_limit(self, msg):
        speed_limit = msg.data
        new_state = self.BLOCKED if speed_limit <= cfg.STOP_THRESHOLD else self.CLEAR

        if new_state != self.state:
            self.state = new_state
            self._publish_state()
            label = 'BLOCKED' if self.state == self.BLOCKED else 'CLEAR'
            self.get_logger().info(f'-> {label} (speed_limit={speed_limit:.3f})')

    def _publish_state(self):
        out = Int32()
        out.data = self.state
        self.pub_status.publish(out)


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
