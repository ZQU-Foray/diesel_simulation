"""pytest 收集期的环境准备：缺 ROS 2 环境时带着它重跑整个进程。

为什么必须放在 conftest.py 而不是某个 test_*.py 里
------------------------------------------------
pytest 在**收集阶段**才 import 非测试模块式的用例文件，此时 `pytest_configure`
早就在加载 conftest 的那一轮触发完了，写在用例文件里的 `pytest_configure`
永远不会被调用（写错了也不会报错，只会静默失效）。conftest.py 则是收集前就
import 的，放在这里才能赶在用例模块被 import 之前把进程换掉。

为什么需要重跑
--------------
`test_navigation_sim_launch.py` 要真实装配 launch 描述树，绕不开 `launch_ros`。
但调用这个测试的地方未必 source 过 ROS：CI 的 `colcon test` 自带 source，
而 `dev_task` 的验证命令、或裸 shell 里直接敲 `pytest` 都不会。让用例自己把
环境备齐，比在每处调用点重复写 `source` 可靠。
"""

from __future__ import annotations

import pathlib
import shutil
import subprocess
import sys

# 只 source ROS 发行版，**不** source 工作区 install/setup.bash：那条链会把本包
# 解析到 install/ 下的旧副本，于是测的是别处的代码而不是仓库里的这一份。
# 用例里 ament 的 share 查询另行桩掉，所以工作区 build 与否都不影响结论。
ROS_SETUP = pathlib.Path("/opt/ros/humble/setup.bash")
REEXEC_ENV = "DIESEL_ROS_TEST_REEXEC"

# 工作区内的 Python 包源码根：launch 文件 `from diesel_sim_tools import profile`，
# 而它在 install/ 里只装成 share，不做 site-packages 安装。宁可指向源码也不 source
# 工作区的 install/setup.bash——后者会顺带把本包解析到 install/ 的旧副本。
WORKSPACE_PY_ROOT = (
    pathlib.Path(__file__).resolve().parents[3] / "src" / "diesel_sim_tools"
)


def _sourced_environment():
    """返回「source 过 ROS 发行版」的环境变量副本；取不到就返回 None。

    用 `bash -c 'source …; env -0'` 让 ROS 的 setup.bash 自己算变量，比在这里
    复刻 AMENT_PREFIX_PATH / LD_LIBRARY_PATH 的展开规则可靠。
    """
    if not ROS_SETUP.is_file() or shutil.which("bash") is None:
        return None
    try:
        result = subprocess.run(
            ["bash", "-c", f'source "{ROS_SETUP}" >/dev/null 2>&1; env -0'],
            capture_output=True,
            check=True,
        )
    except (subprocess.CalledProcessError, OSError):
        return None
    env = {}
    for chunk in result.stdout.decode("utf-8", "surrogateescape").split("\0"):
        key, sep, value = chunk.partition("=")
        if sep:
            env[key] = value
    return env


def _ros_environment_ready() -> bool:
    """当前进程能不能 import launch_ros 与 diesel_sim_tools（缺一个都撑不起 launch 文件）。

    先看 `sys.path`（而不是只看 PYTHONPATH）：source 过 ROS 的 shell 里 launch_ros 由
    `dist-packages` 里的 .pth 暴露，PYTHONPATH 可能是空的。
    """
    import os

    if not any(
        (pathlib.Path(entry) / "launch_ros").is_dir() for entry in sys.path if entry
    ):
        return False
    search = list(sys.path) + [
        entry for entry in os.environ.get("PYTHONPATH", "").split(os.pathsep) if entry
    ]
    if not any((pathlib.Path(entry) / "diesel_sim_tools").is_dir() for entry in search):
        return False
    try:
        import launch_ros  # noqa: F401

        import diesel_sim_tools  # noqa: F401
    except ImportError:
        return False
    return True


def pytest_configure(config):

    code = ensure_ros_environment()
    if code is None:
        return
    import pytest

    pytest.exit(
        f"已带着 ROS 环境重跑（退出码 {code}）；本进程按子进程结果退出", returncode=code
    )


def ensure_ros_environment():
    """环境不缺就直接返回 None；缺就带着 ROS 环境重跑整个进程并返回子进程退出码。

    pytest 入口由 `pytest_configure` 调用；直接 `python3 test_xxx.py` 时由用例文件
    的 `__main__` 调用（那时 pytest 不参与，得自己取退出码，不能走 `pytest.exit`）。
    子进程里 `REEXEC_ENV` 已置位，所以最多重跑一次。
    """
    import os

    if _ros_environment_ready() or os.environ.get(REEXEC_ENV):
        return None
    env = _sourced_environment()
    if env is None:
        return None
    entries = [entry for entry in env.get("PYTHONPATH", "").split(os.pathsep) if entry]
    if WORKSPACE_PY_ROOT.is_dir() and str(WORKSPACE_PY_ROOT) not in entries:
        entries.append(str(WORKSPACE_PY_ROOT))
    env["PYTHONPATH"] = os.pathsep.join(entries)
    env[REEXEC_ENV] = "1"
    # 重跑的是父进程的整条命令行（`python3 …`），这样参数、用例名与退出码都对得上。
    argv = getattr(sys, "orig_argv", None) or [sys.executable, *sys.argv]
    sys.stdout.flush()
    sys.stderr.flush()
    return subprocess.call(argv, env=env, cwd=os.getcwd())
