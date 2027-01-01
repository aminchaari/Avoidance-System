import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32, Float64MultiArray, Bool, Int32
from rcl_interfaces.msg import Log

class RoboScope(Node):
    def __init__(self):
        super().__init__('RoboScopeNode')

        #------Attributes------#
        self.x = 0.25
        self.y = 1.0
        self.z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.tar_x = 0.0
        self.tar_y = 0.0

        self.pred_x = 0.0
        self.pred_y = 0.0
        self.pred_z = 0.0

        self.state = 0
        self.safe_speed = 0.0
        self.idle = 1

        self.opp_x = 2.75
        self.opp_y = 1.0
        self.opp_vx = 0.0
        self.opp_vy = 0.0
        self.pending_logs = []

        #------Subscribers------#
        self.odom_sub=self.create_subscription(Vector3, '/robot_pose',self.on_robot_pose,10)
        self.speed_sub=self.create_subscription(Vector3, '/robot_vel_raw', self.on_vel, 10)
        self.tar_sub=self.create_subscription(Vector3, '/robot_target_raw', self.on_target, 10)

        self.pred_sub=self.create_subscription(Vector3 , '/predicted_pose', self.on_predicted_pose, 10)

        self.state_sub = self.create_subscription(Int32 , '/avoidance/status', self.on_avoidance_status, 10)
        self.safe_sub=self.create_subscription(Float32, '/safety/speed_limit', self.on_speed_limit, 10)
        self.start=self.create_subscription(Int32 , '/mission/start', self.on_start, 10)
        self.logs=self.create_subscription(Log , '/rosout' ,self.on_logs, 10)

        self.adv_sub=self.create_subscription(Float64MultiArray, '/opponent/track', self.on_opponent_track,10)

    def on_robot_pose(self, msg: Vector3):
        self.x = msg.x
        self.y = msg.y
        self.z = msg.z

    def on_vel(self, msg: Vector3):
        self.vx = msg.x
        self.vy = msg.y

    def on_target(self, msg: Vector3):
        self.tar_x = msg.x
        self.tar_y = msg.y

    def on_opponent_track(self, msg: Float64MultiArray):
        # [stamp, x, y, vx, vy, sigma, valid]
        self.opp_x = msg.data[1]
        self.opp_y = msg.data[2]
        self.opp_vx = msg.data[3]
        self.opp_vy = msg.data[4]

    def on_speed_limit(self, msg: Float32):
        self.safe_speed = msg.data

    def on_avoidance_status(self, msg: Int32):
        self.state = msg.data

    def on_start(self, msg: Int32):
        self.idle = msg.data

    def on_predicted_pose(self, msg: Vector3):
        self.pred_x = msg.x
        self.pred_y = msg.y
        self.pred_z = msg.z

    def on_logs(self, msg: Log):
        level_map = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
        self.pending_logs.append({
            'time': f"{msg.stamp.sec % 10000}.{msg.stamp.nanosec // 1000000:03d}",
            'node': msg.name,
            'level': level_map.get(msg.level, 'INFO'),
            'msg': msg.msg,
        })
        if len(self.pending_logs) > 100:
            self.pending_logs.pop(0)

def main():
    rclpy.init()
    node = RoboScope()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
