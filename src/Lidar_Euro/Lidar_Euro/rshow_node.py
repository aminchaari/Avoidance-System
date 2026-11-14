"""
rshow_node.py — Pure visualization dashboard and mission control for Eurobot avoidance.
Runs a Tornado web server + WebSocket at http://localhost:8080.
Subscribes to live ROS 2 topics (/robot_pose_raw, /opponent/track, /safety/speed_limit, /rosout).
Never synthesizes mock kinematics or positions; completely decoupled from simulation nodes.
"""
import os
import math
import json
import asyncio
import threading
import tornado.ioloop
import tornado.web
import tornado.websocket

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Vector3, PoseArray, Pose
from std_msgs.msg import Float32, Float64MultiArray, String, Bool, Int32
from rcl_interfaces.msg import Log

from Lidar_Euro.core.safety import slide_position


class RShowNode(Node):
    def __init__(self, ws_hub):
        super().__init__('rshow_node')
        self.hub = ws_hub

        # Publishers (Mission control & parameter tuning)
        self.pub_waypoints = self.create_publisher(PoseArray, '/mission/waypoints', 10)
        self.pub_start = self.create_publisher(Bool, '/mission/start', 10)
        self.pub_reset = self.create_publisher(Bool, '/mission/reset', 10)
        self.pub_opp_speed = self.create_publisher(Float32, '/simulator/opp_max_speed', 10)
        self.pub_margin = self.create_publisher(Float32, '/safety/margin_set', 10)

        # Wire hub callbacks to ROS publishers
        self.hub.on_waypoints_change = self._broadcast_waypoints
        self.hub.on_start_toggle = self._broadcast_start
        self.hub.on_reset_trigger = self._broadcast_reset
        self.hub.on_opp_speed_change = self._broadcast_opp_speed
        self.hub.on_margin_change = self._broadcast_margin

        # Subscribers (Pure observation of real/simulated pipeline)
        self.create_subscription(Vector3, '/robot_pose_raw', self._on_robot_pose, 50)
        self.create_subscription(Vector3, '/robot_vel_raw', self._on_robot_vel, 50)
        self.create_subscription(Vector3, '/robot_cmd_vel_raw', self._on_robot_cmd_vel, 50)
        self.create_subscription(Vector3, '/robot_target_raw', self._on_robot_target, 50)
        self.create_subscription(Float64MultiArray, '/opponent/track', self._on_opponent_track, 50)
        self.create_subscription(Float32, '/safety/speed_limit', self._on_speed_limit, 50)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Int32, '/status', self._on_avoidance_status, status_qos)
        self.create_subscription(Log, '/rosout', self._on_rosout, 50)

        # 30 Hz web broadcast timer
        self.create_timer(1.0 / 30.0, self._render_corridor_and_broadcast)

        self.get_logger().info('RShow Node started. Open http://localhost:8080 in your browser.')

    def _on_robot_pose(self, msg: Vector3):
        r = self.hub.state['robot']
        r['x'] = float(msg.x)
        r['y'] = float(msg.y)
        r['theta'] = float(msg.z)

    def _on_robot_vel(self, msg: Vector3):
        self.hub.state['robot']['v_act'] = float(msg.x)

    def _on_robot_cmd_vel(self, msg: Vector3):
        self.hub.state['robot']['v_cmd'] = float(msg.x)

    def _on_robot_target(self, msg: Vector3):
        self.hub.state['target']['x'] = float(msg.x)
        self.hub.state['target']['y'] = float(msg.y)

    def _on_opponent_track(self, msg: Float64MultiArray):
        # [stamp, x, y, vx, vy, sigma, valid]
        if len(msg.data) >= 7:
            opp = self.hub.state['opp']
            is_valid = bool(msg.data[6] > 0.5)
            opp['valid'] = is_valid
            opp['sigma'] = float(msg.data[5])
            if is_valid:
                opp['x'] = float(msg.data[1])
                opp['y'] = float(msg.data[2])
                opp['vx'] = float(msg.data[3])
                opp['vy'] = float(msg.data[4])

    def _on_speed_limit(self, msg: Float32):
        self.hub.state['safety']['speed_limit'] = float(msg.data)

    def _on_avoidance_status(self, msg: Int32):
        self.hub.state['safety']['status'] = 'BLOCKED' if msg.data == 1 else 'CLEAR'

    def _on_rosout(self, msg: Log):
        level_map = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
        entry = {
            'time': f"{msg.stamp.sec % 10000}.{msg.stamp.nanosec // 1000000:03d}",
            'node': msg.name,
            'level': level_map.get(msg.level, 'INFO'),
            'msg': msg.msg
        }
        self.hub.add_log(entry)

    def _broadcast_waypoints(self, wps):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for w in wps:
            p = Pose()
            p.position.x = float(w['x'])
            p.position.y = float(w['y'])
            msg.poses.append(p)
        self.pub_waypoints.publish(msg)

    def _broadcast_start(self, is_running):
        msg = Bool()
        msg.data = bool(is_running)
        self.pub_start.publish(msg)

    def _broadcast_reset(self):
        msg = Bool()
        msg.data = True
        self.pub_reset.publish(msg)

    def _broadcast_opp_speed(self, speed):
        msg = Float32()
        msg.data = float(speed)
        self.pub_opp_speed.publish(msg)

    def _broadcast_margin(self, margin):
        msg = Float32()
        msg.data = float(margin)
        self.pub_margin.publish(msg)

    def _render_corridor_and_broadcast(self):
        r = self.hub.state['robot']
        cfg = self.hub.state['config']
        tgt = self.hub.state['target']

        dx = tgt['x'] - r['x']
        dy = tgt['y'] - r['y']
        dist_to_goal = math.hypot(dx, dy)

        v_eff = max(r['v_act'], 0.05)
        t_stop = cfg['t_lat'] + v_eff / cfg['a_brake']
        hw = cfg['robot_half_w']
        hl = cfg['robot_half_h']
        cos_th = math.cos(r['theta'])
        sin_th = math.sin(r['theta'])

        max_slide = min(slide_position(v_eff, t_stop, cfg['t_lat'], cfg['a_brake']), dist_to_goal)

        corridor = [
            {'x': r['x'] + hl * cos_th - hw * sin_th, 'y': r['y'] + hl * sin_th + hw * cos_th},
            {'x': r['x'] + (hl + max_slide) * cos_th - hw * sin_th, 'y': r['y'] + (hl + max_slide) * sin_th + hw * cos_th},
            {'x': r['x'] + (hl + max_slide) * cos_th + hw * sin_th, 'y': r['y'] + (hl + max_slide) * sin_th - hw * cos_th},
            {'x': r['x'] + hl * cos_th + hw * sin_th, 'y': r['y'] + hl * sin_th - hw * cos_th}
        ]
        self.hub.state['safety']['braking_corridor'] = corridor

        self.hub.broadcast()


class WebSocketHub:
    def __init__(self):
        self.clients = set()
        self.pending_logs = []
        self.loop = None

        # Callbacks hooked up by RShowNode
        self.on_waypoints_change = None
        self.on_start_toggle = None
        self.on_reset_trigger = None
        self.on_opp_speed_change = None
        self.on_margin_change = None

        self.state = {
            'robot': {'x': 0.25, 'y': 1.00, 'theta': 0.0, 'v_act': 0.0, 'v_cmd': 0.0},
            'target': {'x': 0.25, 'y': 1.00},
            'waypoints': [],
            'current_wp_idx': 0,
            'opp': {'x': 2.75, 'y': 1.00, 'vx': 0.0, 'vy': 0.0, 'sigma': 0.03, 'valid': False},
            'safety': {'speed_limit': 1.0, 'status': 'CLEAR', 'braking_corridor': []},
            'config': {
                'v_max': 1.0, 'a_accel': 1.5, 'a_decel': 1.5, 'a_brake': 2.0, 't_lat': 0.08,
                'margin': 0.05, 'opp_radius': 0.15, 'opp_v_max': 1.2,
                'robot_half_w': 0.15, 'robot_half_h': 0.15
            },
            'flags': {'running': False}
        }

    def add_log(self, entry):
        self.pending_logs.append(entry)
        if len(self.pending_logs) > 100:
            self.pending_logs.pop(0)

    def broadcast(self):
        if not self.clients or not self.loop:
            return
        payload = {
            'robot': self.state['robot'],
            'safety': self.state['safety'],
            'waypoints': self.state['waypoints'],
            'current_wp_idx': self.state['current_wp_idx'],
            'opp': self.state['opp'],
            'flags': self.state['flags'],
            'config': self.state['config']
        }
        if self.pending_logs:
            payload['logs'] = list(self.pending_logs)
            self.pending_logs.clear()

        msg = json.dumps(payload)

        def _send():
            for c in list(self.clients):
                try:
                    c.write_message(msg)
                except Exception:
                    self.clients.discard(c)

        try:
            self.loop.add_callback(_send)
        except Exception:
            pass


class WSHandler(tornado.websocket.WebSocketHandler):
    def initialize(self, hub):
        self.hub = hub

    def check_origin(self, origin):
        return True

    def open(self):
        self.hub.clients.add(self)

    def on_close(self):
        self.hub.clients.discard(self)

    def on_message(self, message):
        try:
            data = json.loads(message)
            msg_type = data.get('type')

            if msg_type == 'set_waypoints':
                wps = data.get('waypoints', [])
                self.hub.state['waypoints'] = wps
                if self.hub.on_waypoints_change:
                    self.hub.on_waypoints_change(wps)

            elif msg_type == 'toggle_start':
                running = bool(data.get('running', False))
                self.hub.state['flags']['running'] = running
                if self.hub.on_start_toggle:
                    self.hub.on_start_toggle(running)

            elif msg_type == 'reset':
                self.hub.state['flags']['running'] = False
                self.hub.state['waypoints'] = []
                self.hub.state['robot'] = {'x': 0.25, 'y': 1.00, 'theta': 0.0, 'v_act': 0.0, 'v_cmd': 0.0}
                self.hub.state['opp'] = {'x': 2.75, 'y': 1.00, 'vx': 0.0, 'vy': 0.0, 'sigma': 0.03, 'valid': False}
                if self.hub.on_reset_trigger:
                    self.hub.on_reset_trigger()

            elif msg_type == 'set_opp_vmax':
                v = float(data.get('opp_v_max', 1.2))
                self.hub.state['config']['opp_v_max'] = v
                if self.hub.on_opp_speed_change:
                    self.hub.on_opp_speed_change(v)

            elif msg_type == 'set_margin':
                m = float(data.get('margin', 0.05))
                self.hub.state['config']['margin'] = m
                if self.hub.on_margin_change:
                    self.hub.on_margin_change(m)

        except Exception:
            pass


def make_app(hub):
    static_dir = os.path.join(os.path.dirname(__file__), 'rshow')
    return tornado.web.Application([
        (r"/ws", WSHandler, dict(hub=hub)),
        (r"/(.*)", tornado.web.StaticFileHandler, {"path": static_dir, "default_filename": "index.html"}),
    ])


def start_tornado(app, hub, port=8080):
    asyncio.set_event_loop(asyncio.new_event_loop())
    hub.loop = tornado.ioloop.IOLoop.current()
    app.listen(port)
    hub.loop.start()


def main():
    rclpy.init()
    hub = WebSocketHub()
    node = RShowNode(hub)

    app = make_app(hub)
    server_thread = threading.Thread(target=start_tornado, args=(app, hub, 8080), daemon=True)
    server_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
