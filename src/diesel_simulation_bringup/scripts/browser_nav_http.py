"""在本地回环地址提供导航观测页面及只读快照。"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Lock


class BrowserServer(ThreadingHTTPServer):
    """供 HTTP 请求处理器读取同一次更新的 ROS 状态和地图快照。"""

    def __init__(self, port, web_dir):
        self.assets = {
            "/": ("text/html; charset=utf-8", (web_dir / "index.html").read_bytes()),
            "/app.js": (
                "text/javascript; charset=utf-8",
                (web_dir / "app.js").read_bytes(),
            ),
            "/style.css": (
                "text/css; charset=utf-8",
                (web_dir / "style.css").read_bytes(),
            ),
        }
        self._snapshot_lock = Lock()
        self._snapshot = None, None
        super().__init__(("127.0.0.1", port), BrowserHandler)

    def publish(self, state, grid):
        """在同一次加锁操作中替换状态和可选的地图 JSON 数据。"""
        with self._snapshot_lock:
            self._snapshot = state, grid

    def response(self, path):
        """返回指定路由的 HTTP 状态码、媒体类型和响应体。"""
        if path in self.assets:
            return 200, *self.assets[path]
        if path in ("/api/state", "/api/map"):
            with self._snapshot_lock:
                state, grid = self._snapshot
            payload = state if path == "/api/state" else grid
            if payload is None:
                return 503, "application/json", b'{"error":"not_available"}'
            return 200, "application/json", payload
        return 404, "text/plain; charset=utf-8", b"Not found"


class BrowserHandler(BaseHTTPRequestHandler):
    """处理导航观测页面固定路由的只读请求。"""

    def _serve(self, include_body):
        status, media_type, payload = self.server.response(self.path)
        self.send_response(status)
        self.send_header("Content-Type", media_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if include_body:
            self.wfile.write(payload)

    def do_GET(self):
        self._serve(include_body=True)

    def do_HEAD(self):
        self._serve(include_body=False)

    def log_message(self, format, *args):
        # 忽略例行轮询的访问日志，便于在终端查看 ROS 状态。
        pass
