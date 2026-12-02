import os
import rclpy
try:
    from .RoboScope import RoboScope
    from .server import WebSocketServer
except ImportError:
    from RoboScope import RoboScope
    from server import WebSocketServer


def main():
    rclpy.init()
    node = RoboScope()

    frontend_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'frontend')
    server = WebSocketServer()
    server.start(frontend_dir, port=8080)

    def push_to_web():
        payload = {
            'odom-x': node.x,
            'odom-y': node.y,
            'odom-theta': node.z,
            'speed-vx': node.vx,
            'speed-vy': node.vy,
            'opp-x': node.opp_x,
            'opp-y': node.opp_y,
            'opp-vx': node.opp_vx,
            'opp-vy': node.opp_vy,
            'pred-x': node.pred_x,
            'pred-y': node.pred_y,
            'pred-theta': node.pred_z,
        }
        if node.pending_logs:
            payload['logs'] = list(node.pending_logs)
            node.pending_logs.clear()
        server.broadcast(payload)

    node.create_timer(1.0 / 30.0, push_to_web)
    print('RoboScope running at http://localhost:8080')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
