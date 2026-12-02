import json
import asyncio
import threading
import tornado.ioloop
import tornado.web
import tornado.websocket

class WSHandler(tornado.websocket.WebSocketHandler):
    def initialize(self, hub):
        self.hub = hub

    def check_origin(self, origin):
        return True

    def open(self):
        self.hub.clients.add(self)

    def on_close(self):
        self.hub.clients.discard(self)

class WebSocketServer:
    def __init__(self):
        self.clients = set()
        self.loop = None

    def broadcast(self, data: dict):
        if not self.clients or not self.loop:
            return
        msg = json.dumps(data)
        def _send():
            for c in list(self.clients):
                try:
                    c.write_message(msg)
                except Exception:
                    self.clients.discard(c)

        self.loop.add_callback(_send)
        
    def start(self, frontend_dir: str, port: int = 8080):
        app = tornado.web.Application([
            (r"/ws", WSHandler, dict(hub=self)),
            (r"/(.*)", tornado.web.StaticFileHandler, {
                "path": frontend_dir,
                "default_filename": "index.html",
            }),
        ])

        def _run():
            asyncio.set_event_loop(asyncio.new_event_loop())
            self.loop = tornado.ioloop.IOLoop.current()
            app.listen(port)
            self.loop.start()

        threading.Thread(target=_run, daemon=True).start()