#!/usr/bin/env python3
"""
Fixed lidar -> candidate beacon positions in MAP frame.
Plain Python, no numpy. Light enough for a Raspberry Pi.
"""
import math                                   # cos, sin, hypot, radians...

import rclpy                                  # ROS 2 for Python
from rclpy.node import Node                   # base class of every node
from rclpy.qos import qos_profile_sensor_data # the QoS lidar drivers use
from sensor_msgs.msg import LaserScan         # type of the /scan message


class BeaconLocator(Node):
    def __init__(self):
        super().__init__('beacon_locator')    # name of the node

        # ---- Settings you can change from the terminal (-p name:=value) ----
        # Where the lidar stands on the map (meters), and where its 0 deg points
        self.declare_parameter('lidar_x', 1.75)
        self.declare_parameter('lidar_y', -0.07)
        #self.declare_parameter('lidar_yaw', 3.31)     # radians (RPLidar A1)
        #self.declare_parameter('angle_sign', -1.0)    # radians (RPLidar A1)
        self.declare_parameter('lidar_yaw', 3.6)     # radians (LD19)
        self.declare_parameter('angle_sign', -1.0)    # 1.0 or -1.0

        # Detection settings
        self.declare_parameter('min_range', 0.20)    # ignore closer than this
        self.declare_parameter('max_range', 1.50)    # ignore farther than this
        self.declare_parameter('min_points', 7)      # dots needed on the beacon
        self.declare_parameter('min_width', 0.05)    # beacon is at least 5 cm wide
        self.declare_parameter('max_width', 0.15)    # beacon is at most 15 cm wide
        self.declare_parameter('gap_factor', 3.0)    # how far apart dots may be
        self.declare_parameter('gap_floor', 0.04)    # but never less than 4 cm
        self.declare_parameter('depth', 0.0)        # we see the front face only

        # Read each setting ONCE and keep it in a variable (faster than
        # asking ROS for it on every scan)
        self.lidar_x = self.get_parameter('lidar_x').value
        self.lidar_y = self.get_parameter('lidar_y').value
        self.lidar_yaw = self.get_parameter('lidar_yaw').value # radians 
        self.angle_sign = self.get_parameter('angle_sign').value
        self.min_range = self.get_parameter('min_range').value
        self.max_range = self.get_parameter('max_range').value
        self.min_points = self.get_parameter('min_points').value
        self.min_width = self.get_parameter('min_width').value
        self.max_width = self.get_parameter('max_width').value
        self.gap_factor = self.get_parameter('gap_factor').value
        self.gap_floor = self.get_parameter('gap_floor').value
        self.depth = self.get_parameter('depth').value

        # "Call self.scan_cb every time a message arrives on /scan"
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info('beacon_locator started')

    # ------------------------------------------------------------------
    # Called once per scan (about 7 times per second)
    # ------------------------------------------------------------------
    def scan_cb(self, scan):
        step = abs(scan.angle_increment)   # angle between two numbers (rad)

        cluster = []        # the group of dots we are building now
        last_i = -10        # list position of the previous good dot
        last_x = 0.0        # x of the previous good dot
        last_y = 0.0        # y of the previous good dot

        # Go through the list of distances, one by one
        for i in range(len(scan.ranges)):
            r = scan.ranges[i]             # distance in meters

            # Keep only distances between min_range and max_range.
            # An empty measurement is 'inf' (or nan): both fail this test,
            # so one line removes them too.
            if not (self.min_range < r < self.max_range):
                continue

            # Step 2: angle of this number
            angle = scan.angle_min + i * scan.angle_increment

            # Step 3: distance + angle -> x and y (lidar frame)
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            # Is this dot close enough to the previous dot to be the same object?
            # The allowed gap grows with distance (dots spread out far away).
            gap = max(self.gap_floor, self.gap_factor * r * step)
            neighbour = (i - last_i) <= 2     # at most 1 empty number between
            close = neighbour and math.hypot(x - last_x, y - last_y) <= gap

            # If it is NOT the same object, finish the current group
            if cluster and not close:
                self.check_cluster(cluster)
                cluster = []

            # Add this dot to the current group
            cluster.append((r, angle, x, y))
            last_i = i
            last_x = x
            last_y = y

        # The last group is not closed by a next dot, so check it here
        if cluster:
            self.check_cluster(cluster)

    # ------------------------------------------------------------------
    # Decide if a group of dots looks like the beacon, and print its position
    # ------------------------------------------------------------------
    def check_cluster(self, cluster):
        n = len(cluster)                   # number of dots in the group

        # Too few dots: probably noise
        if n < self.min_points:
            return

        # Width = distance from the first dot to the last dot
        first = cluster[0]
        last = cluster[-1]
        width = math.hypot(last[2] - first[2], last[3] - first[3])

        # Too wide: it is a wall or a big object, not the beacon
        if width > self.max_width:
            return

        # Too small: noise , not the beacon
        if width < self.min_width:
            return

        # Average distance and average angle of the group
        r_sum = 0.0
        a_sum = 0.0
        for dot in cluster:
            r_sum += dot[0]
            a_sum += dot[1]
        r = r_sum / n + self.depth         # push a little: we see the front face
        theta = a_sum / n

        # Lidar polar -> map x and y
        a = self.angle_sign * theta + self.lidar_yaw
        map_x = self.lidar_x + r * math.cos(a)
        map_y = self.lidar_y + r * math.sin(a)

        self.get_logger().info(
            f'n={n} width={width * 100:.0f}cm  '
            f'r={r:.2f}m angle={math.degrees(theta):.0f}deg  '
            f'map x={map_x:.2f} y={map_y:.2f}')


def main(args=None):
    rclpy.init(args=args)           
    node = BeaconLocator()          
    try:
        rclpy.spin(node)            
    except KeyboardInterrupt:    
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()