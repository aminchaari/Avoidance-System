"""
a1_detection.py — ROS 2 node: /A1_scan + robot pose/vel -> /opponent_pose_raw_A1.
Deskews the robot-mounted RPLIDAR A1 scan, clusters points, filters beacon,
transforms to map frame using live /robot_pose_raw, and filters out walls.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.beacon import filter_beacon, push_and_transform
from Lidar_Euro.core.deskew import deskew_scan, cluster_points


class A1DetectionNode(Node):

    def __init__(self):
        super().__init__('a1_detection')
        self.x = None
        self.y = None
        self.theta = None
        self.v_linear = 0.0
        self.omega = 0.0

        self.sub_scan = self.create_subscription(
            LaserScan, cfg.A1_SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)
        self.sub_pose = self.create_subscription(
            Vector3, '/robot_pose_raw', self._on_pose, 10)
        self.sub_vel = self.create_subscription(
            Vector3, '/robot_vel_raw', self._on_vel, 10)

        self.pub_pos = self.create_publisher(Vector3, '/opponent_pose_raw_A1', 10)

        self.get_logger().info(f'a1_detection ready ({cfg.A1_SCAN_TOPIC} -> /opponent_pose_raw_A1)')

    def _on_pose(self, msg):
        self.x = msg.x
        self.y = msg.y
        self.theta = msg.z

    def _on_vel(self, msg):
        self.v_linear = msg.x
        self.omega = msg.y

    def _on_scan(self, scan):
        if self.x is None or self.theta is None:
            return

        scan_duration = scan.scan_time if scan.scan_time > 0.0 else cfg.A1_SCAN_DURATION

        # Deskew scan using current linear + angular velocity
        points = deskew_scan(
            scan.ranges, scan.angle_min, scan.angle_increment,
            scan_duration, self.v_linear, self.omega,
            cfg.A1_MIN_RANGE, cfg.A1_MAX_RANGE)

        clusters = cluster_points(points, cfg.CLUSTER_GAP)

        # Compute A1 pose in map frame from robot pose + mount offset
        cos_t = math.cos(self.theta)
        sin_t = math.sin(self.theta)
        a1_x = self.x + cfg.A1_OFFSET_X * cos_t - cfg.A1_OFFSET_Y * sin_t
        a1_y = self.y + cfg.A1_OFFSET_X * sin_t + cfg.A1_OFFSET_Y * cos_t
        a1_yaw = self.theta + cfg.A1_YAW

        margin = cfg.WALL_MASK_MARGIN
        for cl in clusters:
            result = filter_beacon(cl, cfg.MIN_POINTS, cfg.MIN_CHORD, cfg.MAX_CHORD)
            if result is None:
                continue

            r_mean, theta_mean, _ = result
            mx, my = push_and_transform(
                r_mean, theta_mean, cfg.BEACON_RADIUS,
                a1_x, a1_y, a1_yaw, cfg.A1_ANGLE_SIGN)

            # Reject detections on or outside table walls
            if not (margin <= mx <= cfg.FIELD_W - margin and margin <= my <= cfg.FIELD_H - margin):
                continue

            msg = Vector3()
            msg.x = mx
            msg.y = my
            msg.z = 0.0
            self.pub_pos.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = A1DetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
