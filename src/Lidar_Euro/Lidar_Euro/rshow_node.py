"""
rshow_node.py — Interactive web studio and STM32 motion mimic simulator for Eurobot avoidance.
Runs a Tornado web server + WebSocket at http://localhost:8080.
Publishes mock STM32 topics (/robot_pose_raw, /robot_vel_raw, /robot_cmd_vel_raw, /robot_target_raw)
and mock opponent position (/opponent/position) while listening to /safety/speed_limit and /rosout.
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
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32, Float64MultiArray, String
from rcl_interfaces.msg import Log

from Lidar_Euro.core.safety import slide_position


class RShowNode(Node):
    def __init__(self, ws_hub):
        super().__init__('rshow_node')
        self.hub = ws_hub

        # Publishers (Mimicking STM32 + Lidar)
        self.pub_pose = self.create_publisher(Vector3, '/robot_pose_raw', 10)
        self.pub_vel = self.create_publisher(Vector3, '/robot_vel_raw', 10)
        self.pub_cmd_vel = self.create_publisher(Vector3, '/robot_cmd_vel_raw', 10)
        self.pub_target = self.create_publisher(Vector3, '/robot_target_raw', 10)
        self.pub_opp_pos = self.create_publisher(Vector3, '/opponent/position', 10)
        self.pub_margin = self.create_publisher(Float32, '/safety/margin_set', 10)

        # Subscribers (Listening to real avoidance pipeline)
        self.create_subscription(Float32, '/safety/speed_limit', self._on_speed_limit, 10)
        self.create_subscription(Float64MultiArray, '/opponent/track', self._on_opponent_track, 10)
        self.create_subscription(String, '/avoidance/status', self._on_avoidance_status, 10)
        self.create_subscription(Log, '/rosout', self._on_rosout, 50)

        # Simulation loop at 50 Hz
        self.timer = self.create_timer(1.0 / 50.0, self._sim_tick)
        self.last_tick = self.get_clock().now().nanoseconds * 1e-9

        # Avoidance pipeline feedback
        self.current_limit = 1.0
        self.current_status = "CLEAR"

        self.get_logger().info('RShow Node started. Open http://localhost:8080 in your browser.')

    def _on_speed_limit(self, msg: Float32):
        self.current_limit = float(msg.data)
        self.hub.state['safety']['speed_limit'] = self.current_limit

    def _on_opponent_track(self, msg: Float64MultiArray):
        if len(msg.data) >= 7:
            self.hub.state['opp']['vx'] = msg.data[3]
            self.hub.state['opp']['vy'] = msg.data[4]
            self.hub.state['opp']['sigma'] = msg.data[5]
            self.hub.state['opp']['valid'] = bool(msg.data[6] > 0.5)

    def _on_avoidance_status(self, msg: String):
        self.current_status = msg.data
        self.hub.state['safety']['status'] = self.current_status

    def _on_rosout(self, msg: Log):
        level_map = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
        level_str = level_map.get(msg.level, 'INFO')
        entry = {
            'time': f"{msg.stamp.sec % 10000}.{msg.stamp.nanosec // 1000000:03d}",
            'node': msg.name,
            'level': level_str,
            'msg': msg.msg
        }
        self.hub.add_log(entry)

    def _sim_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = now - self.last_tick
        self.last_tick = now
        if dt <= 0.0 or dt > 0.2:
            return

        r = self.hub.state['robot']
        waypoints = self.hub.state['waypoints']
        current_wp_idx = self.hub.state['current_wp_idx']
        opp = self.hub.state['opp']
        cfg = self.hub.state['config']
        flags = self.hub.state['flags']

        # Determine current target
        if waypoints and current_wp_idx < len(waypoints):
            current_target = waypoints[current_wp_idx]
        else:
            current_target = self.hub.state['target']

        # ── 1. STM32 Motion Mimic ──
        dx = current_target['x'] - r['x']
        dy = current_target['y'] - r['y']
        dist_to_goal = math.hypot(dx, dy)

        is_running = flags.get('running', False)

        if is_running and dist_to_goal > 0.03:
            # Desired heading to goal
            target_heading = math.atan2(dy, dx)
            heading_diff = math.atan2(math.sin(target_heading - r['theta']),
                                      math.cos(target_heading - r['theta']))

            # Turn towards target
            r['theta'] += math.copysign(min(abs(heading_diff), 4.0 * dt), heading_diff)

            # Trapezoidal profile calculation
            a_decel = max(0.1, cfg['a_decel'])
            v_max = cfg['v_max']
            a_accel = cfg['a_accel']

            d_decel = (r['v_act'] ** 2) / (2.0 * a_decel)
            if dist_to_goal <= d_decel:
                v_target = math.sqrt(2.0 * a_decel * dist_to_goal)
            else:
                v_target = min(v_max, r['v_act'] + a_accel * dt)

            # If still aligning (> 30 deg), drive slower forward while turning
            if abs(heading_diff) > 0.5:
                v_target *= max(0.1, math.cos(heading_diff))

            r['v_cmd'] = v_target

            # Clamped by safety limit
            allowed_v = min(v_target, self.current_limit)
            if allowed_v < r['v_act']:
                r['v_act'] = max(0.0, r['v_act'] - cfg['a_brake'] * dt)
            else:
                r['v_act'] = min(allowed_v, r['v_act'] + a_accel * dt)

            r['x'] += r['v_act'] * math.cos(r['theta']) * dt
            r['y'] += r['v_act'] * math.sin(r['theta']) * dt
        elif is_running and dist_to_goal <= 0.03:
            # Reached current waypoint
            r['v_act'] = 0.0
            r['v_cmd'] = 0.0
            if waypoints and current_wp_idx < len(waypoints) - 1:
                self.hub.state['current_wp_idx'] += 1
            else:
                # All waypoints completed
                flags['running'] = False
        else:
            # Turning on spot / paused
            r['v_act'] = max(0.0, r['v_act'] - cfg['a_brake'] * dt)
            r['v_cmd'] = max(0.05, r['v_act']) if is_running else 0.0

        # ── 2. Compute Corridor Polygon for Canvas Render ──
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

        # ── 3. Publish to ROS 2 Topics if enabled ──
        if flags.get('ros_publish', True):
            p_msg = Vector3(x=float(r['x']), y=float(r['y']), z=float(r['theta']))
            self.pub_pose.publish(p_msg)

            v_msg = Vector3(x=float(r['v_act']), y=0.0, z=0.0)
            self.pub_vel.publish(v_msg)

            cv_msg = Vector3(x=float(r['v_cmd']), y=0.0, z=0.0)
            self.pub_cmd_vel.publish(cv_msg)

            tg_msg = Vector3(x=float(current_target['x']), y=float(current_target['y']), z=0.0)
            self.pub_target.publish(tg_msg)

            op_msg = Vector3(x=float(opp['x']), y=float(opp['y']), z=0.0)
            self.pub_opp_pos.publish(op_msg)

            # Broadcast live safety margin
            m_msg = Float32()
            m_msg.data = float(cfg.get('margin', 0.15))
            self.pub_margin.publish(m_msg)

        # Broadcast state
        self.hub.broadcast()


class WebSocketHub:
    def __init__(self):
        self.clients = set()
        self.pending_logs = []
        self.loop = None
        self.state = {
            'robot': {'x': 0.5, 'y': 1.0, 'theta': 0.0, 'v_act': 0.0, 'v_cmd': 0.0},
            'target': {'x': 2.5, 'y': 1.0},
            'waypoints': [{'x': 2.5, 'y': 1.0}],
            'current_wp_idx': 0,
            'opp': {'x': 1.8, 'y': 1.0, 'vx': 0.0, 'vy': 0.0, 'sigma': 0.03, 'valid': True},
            'safety': {'speed_limit': 1.0, 'status': 'CLEAR', 'braking_corridor': []},
            'config': {
                'v_max': 1.0, 'a_accel': 1.5, 'a_decel': 1.5, 'a_brake': 2.0, 't_lat': 0.08,
                'margin': 0.05, 'opp_radius': 0.15, 'robot_half_w': 0.15, 'robot_half_h': 0.15,
                'rise_rate': 2.0
            },
            'flags': {'running': False, 'ros_publish': True}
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
            'flags': self.state['flags']
        }
        if self.pending_logs:
            payload['logs'] = list(self.pending_logs)
            self.pending_logs.clear()

        msg = json.dumps(payload)

        # Thread-safe dispatch to Tornado event loop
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
            if msg_type == 'sync_state':
                if 'target' in data:
                    self.hub.state['target'].update(data['target'])
                if 'waypoints' in data:
                    self.hub.state['waypoints'] = data['waypoints']
                if 'current_wp_idx' in data:
                    self.hub.state['current_wp_idx'] = data['current_wp_idx']
                if 'opp' in data:
                    self.hub.state['opp'].update(data['opp'])
                if 'robot' in data and data['robot']:
                    self.hub.state['robot'].update(data['robot'])
                if 'config' in data:
                    self.hub.state['config'].update(data['config'])
                if 'flags' in data:
                    self.hub.state['flags'].update(data['flags'])
            elif msg_type == 'move_opp':
                # Move adversary by dx, dy
                opp = self.hub.state['opp']
                opp['x'] = max(0.1, min(2.9, opp['x'] + data.get('dx', 0.0)))
                opp['y'] = max(0.1, min(1.9, opp['y'] + data.get('dy', 0.0)))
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
