"""
calib_position_error.py — Milestone 1 Dynamic Odometry vs Lidar Calibrator.
Subscribes to:
  - Lidar position: /opponent/position (Float64MultiArray [x, y])
  - Robot odometry: /robot_pose_raw or /odom (Vector3 [x, y, theta])
Computes live error: dX, dY, and Total Euclidean Error in mm.
Target: Total Error <= 15 mm.
"""
import math
import rclpy
from rclpy.node import Node
import message_filters
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Vector3


class CalibPositionErrorNode(Node):

    def __init__(self):
        super().__init__('calib_position_error')

        self.declare_parameter('odom_topic', '/robot_pose_raw')
        self.declare_parameter('lidar_pos_topic', '/opponent/position')
        self.declare_parameter('mast_offset_x', 0.0)  # offset from robot center along heading (m)
        self.declare_parameter('slop_sec', 0.1)

        odom_top = self.get_parameter('odom_topic').get_parameter_value().string_value
        lidar_top = self.get_parameter('lidar_pos_topic').get_parameter_value().string_value
        slop = self.get_parameter('slop_sec').get_parameter_value().double_value

        self.sub_lidar = message_filters.Subscriber(self, Float64MultiArray, lidar_top)
        self.sub_odom = message_filters.Subscriber(self, Vector3, odom_top)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.sub_lidar, self.sub_odom],
            queue_size=10,
            slop=slop
        )
        self.sync.registerCallback(self._on_sync)

        self.get_logger().info(f'Position Calibrator live: {lidar_top} vs {odom_top}')
        self.get_logger().info('Target: Total Euclidean Error <= 15.0 mm')

    def _on_sync(self, lidar_msg: Float64MultiArray, odom_msg: Vector3):
        if len(lidar_msg.data) < 2:
            return

        x_lidar = lidar_msg.data[0]
        y_lidar = lidar_msg.data[1]

        # Robot center from odometry
        rx = odom_msg.x
        ry = odom_msg.y
        r_th = odom_msg.z  # heading in radians

        # Compensate for physical beacon mast mounting offset if not centered
        mast_off = self.get_parameter('mast_offset_x').get_parameter_value().double_value
        expected_x = rx + mast_off * math.cos(r_th)
        expected_y = ry + mast_off * math.sin(r_th)

        dx = x_lidar - expected_x
        dy = y_lidar - expected_y
        err_mm = math.hypot(dx, dy) * 1000.0

        status = "PASS (<= 15mm)" if err_mm <= 15.0 else "ADJUST LIDAR_X/Y"

        self.get_logger().info(
            f'Odom: ({expected_x:.3f}, {expected_y:.3f}) | '
            f'Lidar: ({x_lidar:.3f}, {y_lidar:.3f}) | '
            f'dX: {dx*1000:+.1f}mm, dY: {dy*1000:+.1f}mm | '
            f'Error: {err_mm:.1f}mm | [{status}]'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CalibPositionErrorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
