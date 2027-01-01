"""
ld19_detection.py — ROS 2 node: /ld19_scan -> /opponent_pose_raw_LD19 at 10 Hz.
Thin wrapper around core/beacon.py. All math lives in core/.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3
from math import cos , sin , hypot


class Ld19DetectionNode(Node):

    def __init__(self):
        super().__init__('ld19_detection')

        #------Attributes------#
        self.masked = 0
        self.wall_mask = 0 
        self.x = 1.502
        self.y = -0.045
        self.yaw = -0.005
        self.sign = -1.0


        #------Subscribers------#
        self.sub_scan = self.create_subscription(LaserScan, '/ld19_scan', self.on_scan, qos_profile_sensor_data)

        #------Publishers------#
        self.pub_pos = self.create_publisher(Vector3, '/opponent_ld19', 10)

        self.get_logger().info('ld19 scan initialized')

    def on_scan(self, scan):
        if self.masked == 0 : 
            self.wall_mask=mask(scan , self.yaw , self.sign)
            self.masked = 1
            self.get_logger().info (f'masked {len(self.wall_mask)} beams')
        
        self.x , self.y = find_cluster()

        #publish what we got
        msg = Vector3()
        msg.x = self.x
        msg.y = self.y
        msg.z = 0.0
        self.pub_pos.publish(msg)

def mask(scan , lidar_yaw , lidar_sign ):
    mask = set()
    for i in range(len(scan.ranges)):
        theta = scan.angle_min + i*scan.angle_increment
        phi = lidar_sign * theta + lidar_yaw
        dx = cos(phi)
        dy = sin(phi)
        if (dy <= 0) :
            mask.add(i)
    return frozenset(mask)  

def find_cluster(scan , mask):
    clusters = []
    current = []
    last_i = 0
    last_x = 0.0
    last_y = 0.0

    for i in range(len(scan.ranges)):
        r = scan.ranges[i]
        if i in mask :
            continue
        if not (0.15 < r < 3.6):
            continue

        phi = i*scan.angle_increment + scan.angle_min
        x = r * cos(phi)
        y = r*sin(phi)

        idx_ok = (i - last_i) <= 3
        dist_ok = idx_ok and hypot(x - last_x, y - last_y) < 0.1

        if current and not dist_ok :
            clusters.append(current)
            current = []

    if current :
        clusters.append(current)
    


    #return fin_x,fin_y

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
