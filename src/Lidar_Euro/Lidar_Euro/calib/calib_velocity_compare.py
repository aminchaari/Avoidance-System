"""
calib_velocity_compare.py — Milestone 2 Calibration Tool.
Compares actual robot encoder speed from STM32 (/stm/speed) with
tracked speed from Lidar (/opponent/track).
Calculates ratio = lidar_speed / stm_speed (target: 0.85 – 1.10).
"""
import math
import rclpy
from rclpy.node import Node
import message_filters
from std_msgs.msg import Float32, Float64MultiArray


class CalibVelocityCompareNode(Node):

    def __init__(self):
        super().__init__('calib_velocity_compare')

        self.declare_parameter('stm_topic', '/stm/speed')
        self.declare_parameter('track_topic', '/opponent/track')
        self.declare_parameter('slop_sec', 0.05)

        stm_top = self.get_parameter('stm_topic').get_parameter_value().string_value
        track_top = self.get_parameter('track_topic').get_parameter_value().string_value
        slop = self.get_parameter('slop_sec').get_parameter_value().double_value

        self.sub_track = message_filters.Subscriber(self, Float64MultiArray, track_top)
        self.sub_stm = message_filters.Subscriber(self, Float32, stm_top)

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.sub_track, self.sub_stm],
            queue_size=10,
            slop=slop
        )
        self.sync.registerCallback(self._on_sync)

        self.pub_ratio = self.create_publisher(Float32, '/calib/velocity_ratio', 10)

        self.sample_count = 0
        self.accum_ratio = 0.0

        self.get_logger().info(
            f'Velocity Compare Node ready. Subscribed to {track_top} & {stm_top} (slop={slop}s).'
        )

    def _on_sync(self, track_msg: Float64MultiArray, stm_msg: Float32):
        if len(track_msg.data) < 5:
            return

        vx = track_msg.data[2]
        vy = track_msg.data[3]
        valid = track_msg.data[6] > 0.5 if len(track_msg.data) >= 7 else True

        if not valid:
            return

        lidar_v = math.hypot(vx, vy)
        stm_v = abs(float(stm_msg.data))

        # Ignore tiny creep to avoid division by zero noise
        if stm_v < 0.05:
            return

        ratio = lidar_v / stm_v
        self.sample_count += 1
        self.accum_ratio += ratio
        avg_ratio = self.accum_ratio / self.sample_count

        msg = Float32()
        msg.data = float(ratio)
        self.pub_ratio.publish(msg)

        status = "OK" if 0.85 <= ratio <= 1.10 else ("LAG (increase ALPHA)" if ratio < 0.85 else "LEAD (decrease ALPHA)")
        self.get_logger().info(
            f'Ratio: {ratio:.3f} (Avg: {avg_ratio:.3f}) | Lidar: {lidar_v:.2f} m/s | STM: {stm_v:.2f} m/s | [{status}]'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CalibVelocityCompareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
