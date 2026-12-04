"""Serve browser snapshots and forward typed commands to the ROS executor."""

import json
from concurrent.futures import Future, TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from queue import Full, Queue
from threading import Lock

COMMANDS = frozenset(
    ("/api/goal/preview", "/api/goal/execute", "/api/goal/cancel", "/api/test/start")
)
# Commands carry only coordinates, map/task IDs or a fixed test name.
MAX_COMMAND_BYTES = 4096
COMMAND_TIMEOUT = 2.0


class BrowserServer(ThreadingHTTPServer):
    """供 HTTP 请求处理器读取同一次更新的 ROS 状态和地图快照。"""

    def __init__(self, port, web_dir, scene=None):
        self.scene = scene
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
        self.commands = Queue(maxsize=8)
        super().__init__(("127.0.0.1", port), BrowserHandler)

    def publish(self, state, grid):
        """在同一次加锁操作中替换状态和可选的地图 JSON 数据。"""
        with self._snapshot_lock:
            self._snapshot = state, grid

    def response(self, path):
        """返回指定路由的 HTTP 状态码、媒体类型和响应体。"""
        path, _, query = path.partition("?")
        if path in self.assets:
            return 200, *self.assets[path]
        if path in ("/api/state", "/api/map"):
            with self._snapshot_lock:
                state, grid = self._snapshot
            payload = state if path == "/api/state" else grid
            if payload is None:
                return 503, "application/json", b'{"error":"not_available"}'
            return 200, "application/json", payload
        if self.scene is not None:
            asset = self.scene.response(path, query)
            if asset is not None:
                return asset
        return 404, "text/plain; charset=utf-8", b"Not found"


class BrowserHandler(BaseHTTPRequestHandler):
    """Handle same-origin JSON commands and read-only snapshots on loopback."""

    timeout = 5.0

    def _reply(self, status, media_type, payload, include_body=True):
        self.send_response(status)
        self.send_header("Content-Type", media_type)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if include_body:
            self.wfile.write(payload)

    def do_GET(self):
        self._reply(*self.server.response(self.path))

    def do_HEAD(self):
        self._reply(*self.server.response(self.path), include_body=False)

    def _json(self, status, payload):
        self._reply(
            status, "application/json", json.dumps(payload, ensure_ascii=False).encode()
        )

    def do_POST(self):
        port = self.server.server_port
        host = self.headers.get("Host")
        origin = self.headers.get("Origin")
        allowed = (f"localhost:{port}", f"127.0.0.1:{port}")
        if host not in allowed or (origin is not None and origin != f"http://{host}"):
            self._json(403, {"error": "仅允许从本地同源页面提交命令"})
            return
        if self.path not in COMMANDS:
            self._json(404, {"error": "未知命令"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= MAX_COMMAND_BYTES:
                self._json(413, {"error": "命令长度无效"})
                return
            if self.headers.get_content_type() != "application/json":
                self._json(415, {"error": "命令必须使用 JSON"})
                return
            payload = json.loads(self.rfile.read(size))
        except (ValueError, RecursionError):
            self._json(400, {"error": "命令 JSON 无效"})
            return
        if not isinstance(payload, dict):
            self._json(400, {"error": "命令必须是 JSON 对象"})
            return

        result = Future()
        try:
            self.server.commands.put_nowait((self.path, payload, result))
            status, reply = result.result(timeout=COMMAND_TIMEOUT)
        except Full:
            status, reply = 503, {"error": "命令队列已满"}
        except TimeoutError:
            canceled = result.cancel()
            detail = "命令未提交" if canceled else "提交状态未知，请查看任务状态"
            status, reply = 503, {"error": f"ROS 响应超时，{detail}"}
        self._json(status, reply)

    def log_message(self, format, *args):
        # 忽略例行轮询的访问日志，便于在终端查看 ROS 状态。
        pass
