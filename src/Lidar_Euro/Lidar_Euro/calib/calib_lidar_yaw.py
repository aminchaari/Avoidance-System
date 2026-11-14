"""
calib_lidar_yaw.py — Milestone 1 Step 2 Calibration Tool.
Monitors /opponent/position while moving a beacon in a circle around the Lidar.
Calculates distance r = sqrt((x - lx)^2 + (y - ly)^2).
Logs min/max/oscillation to verify LIDAR_YAW alignment.
"""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from Lidar_Euro.core import config as cfg


class CalibLidarYawNode(Node):

    def __init__(self):
        super().__init__('calib_lidar_yaw')

        self.sub_pos = self.create_subscription(
            Float64MultiArray,
            '/opponent/position',
            self._on_pos,
            10
        )

        self.r_samples = []
        self.timer = self.create_timer(1.0, self._report)
        self.get_logger().info('Lidar YAW Calibration tool running. Circle beacon around lidar.')

    def _on_pos(self, msg: Float64MultiArray):
        if len(msg.data) < 2:
            return
        x, y = msg.data[0], msg.data[1]
        r = math.hypot(x - cfg.LIDAR_X, y - cfg.LIDAR_Y)
        self.r_samples.append(r)

    def _report(self):
        if not self.r_samples:
            return
        r_min = min(self.r_samples)
        r_max = max(self.r_samples)
        r_avg = sum(self.r_samples) / len(self.r_samples)
        delta = r_max - r_min

        status = "ALIGNED (delta <= 0.03m)" if delta <= 0.03 else "DRIFTING (adjust LIDAR_YAW)"
        self.get_logger().info(
            f'Avg R: {r_avg:.3f} m | Min: {r_min:.3f} | Max: {r_max:.3f} | Delta: {delta:.3f} m | [{status}]'
        )
        self.r_samples.clear()


def main(args=None):
    rclpy.init(args=args)
    node = CalibLidarYawNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
