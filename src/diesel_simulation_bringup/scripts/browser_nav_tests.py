"""Run the existing simulation acceptance commands from a fixed local menu."""

import signal
import subprocess
import sys
import tempfile
from pathlib import Path

CHECKS = frozenset(("ready", "a2", "a3", "livox"))
# Each acceptance command prints a short result. Cap verbose diagnostics in HTTP.
OUTPUT_BYTES = 8192


class AcceptanceRun:
    """Retain the output and real exit code of one accept.py invocation."""

    def __init__(self, namespace, field, robot):
        self.args = ["--namespace", namespace, "--field", field, "--robot", robot]
        self.process = None
        self.output = None
        self.run = None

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
            return
        size = self.output.seek(0, 2)
        self.output.seek(max(0, size - OUTPUT_BYTES))
        output = self.output.read().decode("utf-8", errors="replace").strip()
        self.run.update(
            state="passed" if code == 0 else "failed", exit_code=code, output=output
        )
        self.output.close()
        self.process = self.output = None

    def stop(self):
        self.update()
        if not self.busy:
            return
        try:
            if self.run["check"] == "a3":
                self.process.send_signal(signal.SIGUSR1)
            else:
                self.process.terminate()
            self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.update()
