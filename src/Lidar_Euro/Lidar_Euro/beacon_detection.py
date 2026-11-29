"""
opponent_fusion_node.py : ROS 2 node, FUSION ONLY.

Every time a detection arrives from either lidar, it updates the Kalman filter and
publishes the fused position. No timer, no extrapolation: tracking between detections
is the job of the tracker node downstream.

Subscribes:  /opponent_pose_raw_LD19   geometry_msgs/Vector3   (x, y of the beacon, table frame)
             /opponent_pose_raw_A1     geometry_msgs/Vector3
Publishes:   /opponent/position        geometry_msgs/Vector3   (fused x, y), once per accepted detection

The maths lives in core/kalman.py (KalmanTracker). This node only translates.

NOTE: Vector3 has no timestamp, so each detection is dated with the time this node
receives it. If you later publish PointStamped, use msg.header.stamp instead.
"""
from functools import partial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.kalman import KalmanTracker


class OpponentFusionNode(Node):

    def __init__(self):
        super().__init__('opponent_fusion_node')

        # ---------- parameters ----------
        self.declare_parameter('r_std_ld19', 0.03)    # m, LD19 jitter (measure it!)
        self.declare_parameter('r_std_a1', 0.06)      # m, A1 jitter (measure it!)
        self.declare_parameter('accel_std', 3.0)      # m/s^2, how unpredictable the opponent is
        self.declare_parameter('max_lost', 1.0)       # s without detection -> the filter restarts the track

        self.r_ld19 = self.get_parameter('r_std_ld19').value
        self.r_a1 = self.get_parameter('r_std_a1').value

        # ---------- the filter (from core/) ----------
        self.kf = KalmanTracker(accel_std=self.get_parameter('accel_std').value,max_lost=self.get_parameter('max_lost').value)

        # ---------- ROS plumbing ----------
        self.create_subscription(Vector3, '/opponent_pose_raw_LD19',partial(self._on_detection, r_std=self.r_ld19, name='LD19'), 10)
        self.create_subscription(Vector3, '/opponent_pose_raw_A1',partial(self._on_detection, r_std=self.r_a1, name='A1'), 10)

        self.pub_pos = self.create_publisher(Vector3, '/opponent/position', 10)

        self.get_logger().info('opponent_fusion_node ready (fusion only)')

    def _on_detection(self, msg, r_std, name):
        """A detection arrived: update the filter with THAT lidar's noise, publish the result."""
        if not (0.0 <= msg.x <= cfg.FIELD_W and 0.0 <= msg.y <= cfg.FIELD_H):
            self.get_logger().warning(
                f'{name} detection out of field ({msg.x:.2f}, {msg.y:.2f}) ignored',
                throttle_duration_sec=2.0)
            return

        t = self.get_clock().now().nanoseconds * 1e-9
        used = self.kf.update(msg.x, msg.y, t, r_std)

        if not used:                       # rejected (gate) or duplicate time: nothing new to publish
            self.get_logger().warning(
                f'{name} detection not used', throttle_duration_sec=2.0)
            return

        est = self.kf.get(t)               # state right after the update (no extrapolation)
        out = Vector3()
        out.x = est['x']
        out.y = est['y']
        out.z = 0.0
        self.pub_pos.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OpponentFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()