"""
ld19_detection.py — ROS 2 node: /ld19_scan -> /opponent_pose_raw_LD19 at 10 Hz.
Thin wrapper around core/beacon.py. All math lives in core/.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3

from Lidar_Euro.core import config as cfg
from Lidar_Euro.core.beacon import (
    build_wall_mask, cluster_scan, filter_beacon, push_and_transform
)


class Ld19DetectionNode(Node):

    def __init__(self):
        super().__init__('ld19_detection')
        self.wall_mask = None  # built on first scan

        self.sub_scan = self.create_subscription(
            LaserScan, cfg.LD19_SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)

        #self.pub_pos = self.create_publisher(Vector3, '/opponent_pose_raw_LD19', 10)
        self.pub_pos = self.create_publisher(Vector3, '/opponent/position', 10)  #just for testing without A1M8 lidar

        self.get_logger().info(f'ld19_detection ready ({cfg.LD19_SCAN_TOPIC} -> /opponent_pose_raw_LD19)')

    def _on_scan(self, scan):
        # Build wall mask once (needs scan geometry)
        if self.wall_mask is None:
            n = len(scan.ranges)
            self.wall_mask = build_wall_mask(
                scan.angle_min, scan.angle_increment, n,
                cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN,
                cfg.FIELD_W, cfg.FIELD_H, cfg.WALL_MASK_MARGIN)
            self.get_logger().info(f'wall mask: {len(self.wall_mask)} beams masked')

        # Cluster the scan
        clusters = cluster_scan(
            scan.ranges, scan.angle_min, scan.angle_increment,
            cfg.MIN_RANGE, cfg.MAX_RANGE, cfg.CLUSTER_GAP,
            cfg.MAX_INDEX_GAP, self.wall_mask)

        # Check each cluster for beacon match
        for cl in clusters:
            result = filter_beacon(cl, cfg.MIN_POINTS, cfg.MIN_CHORD, cfg.MAX_CHORD)
            if result is None:
                continue

            r_mean, theta_mean, chord_w = result
            mx, my = push_and_transform(
                r_mean, theta_mean, cfg.BEACON_RADIUS,
                cfg.LD19_X, cfg.LD19_Y, cfg.LD19_YAW, cfg.LD19_ANGLE_SIGN)

            if not (0.0 <= mx <= cfg.FIELD_W and 0.0 <= my <= cfg.FIELD_H):
                continue

            # Publish map-frame position
            msg = Vector3()
            msg.x = mx
            msg.y = my
            msg.z = 0.0
            self.pub_pos.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Ld19DetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
