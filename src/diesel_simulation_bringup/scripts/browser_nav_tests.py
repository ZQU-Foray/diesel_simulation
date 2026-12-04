"""Run the existing simulation acceptance commands from a fixed local menu."""

import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

CHECKS = frozenset(("ready", "a2", "a3", "livox"))
# Each acceptance command prints a short result. Cap verbose diagnostics in HTTP.
OUTPUT_BYTES = 8192
# accept.py 的 A3 会留 5 s 等 Nav2 取消，额外留出进程退出和刷日志的时间。
STOP_GRACE_S = 8.0


class AcceptanceRun:
    """Retain the output and real exit code of one accept.py invocation."""

    def __init__(self, namespace, field, robot):
        self.args = ["--namespace", namespace, "--field", field, "--robot", robot]
        self.process = None
        self.output = None
        self.run = None
        self.stop_requested_at = None
        self.stop_reason = ""

    @property
    def busy(self):
        return self.process is not None

    def start(self, check):
        self.update()
        if not isinstance(check, str) or check not in CHECKS:
            raise ValueError("未知的验收用例")
        if self.busy:
            raise ValueError("已有验收在执行")
        # 保留文件句柄，等子进程退出后再读取并关闭。
        output = tempfile.TemporaryFile()  # noqa: SIM115
        argv = [
            sys.executable,
            str(Path(__file__).with_name("accept.py")),
            *self.args,
            check,
        ]
        try:
            self.process = subprocess.Popen(
                argv, stdout=output, stderr=subprocess.STDOUT
            )
        except OSError as error:
            output.close()
            raise ValueError(f"验收进程启动失败，{error}") from error
        self.output = output
        self.run = {"check": check, "state": "running", "exit_code": None, "output": ""}

    def update(self):
        if not self.busy:
            return
        code = self.process.poll()
        if code is None:
            if (
                self.stop_requested_at is not None
                and time.monotonic() - self.stop_requested_at >= STOP_GRACE_S
            ):
                self.process.kill()
            return
        size = self.output.seek(0, 2)
        self.output.seek(max(0, size - OUTPUT_BYTES))
        output = self.output.read().decode("utf-8", errors="replace").strip()
        self.run.update(
            state="passed" if code == 0 and not self.stop_reason else "failed",
            exit_code=code,
            output="\n".join(filter(None, (self.stop_reason, output))),
        )
        self.output.close()
        self.process = self.output = None
        self.stop_requested_at = None
        self.stop_reason = ""

    def request_stop(self, reason):
        """Interrupt an acceptance run without blocking the ROS executor."""
        self.update()
        if not self.busy or self.stop_requested_at is not None:
            return
        self.stop_requested_at = time.monotonic()
        self.stop_reason = reason
        if self.run["check"] == "a3":
            self.process.send_signal(signal.SIGUSR1)
        else:
            self.process.terminate()

    def stop(self):
        self.request_stop("网页服务退出，验收已中止")
        if not self.busy:
            return
        try:
            self.process.wait(timeout=STOP_GRACE_S)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.update()
