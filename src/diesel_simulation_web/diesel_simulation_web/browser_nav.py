"""Expose local simulation diagnostics, Nav2 goals and acceptance runs."""

import json
import math
import signal
import time
from collections import deque
from pathlib import Path
from queue import Empty
from threading import Event, Thread
from uuid import uuid4

import rclpy
from ament_index_python.packages import get_package_share_directory
from diesel_localization_ros.msg import LocalizationState
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.validate_namespace import validate_namespace
from rosgraph_msgs.msg import Clock as ClockMessage
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from diesel_sim_tools import experiment_eval, profile

from .browser_nav_actions import NavigationTask, map_cell, validated_target
from .browser_nav_http import BrowserServer
from .browser_nav_tests import AcceptanceRun
from .browser_scene import BrowserScene

# 每秒生成两次快照，对应浏览器每秒轮询一次。失效阈值为 Fortress 软件渲染和
# 短暂 DDS 调度延迟留出余量，生命周期查询超时单独计算。
UPDATE_INTERVAL_S = 0.5
WALL_STALE_S = 3.0
SIM_STALE_S = 2.5
LIFECYCLE_TIMEOUT_S = 2.0
# D60：同一场景的机器人共用根命名空间下的导航地图。
MAP_TOPIC = "/map"
# Keep about one minute of trajectory at 5 Hz, matching the A3 trace cadence.
TRACE_INTERVAL_S = 0.2
TRACE_POINTS = 300


def _seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def _planar_pose(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return {"x": pose.position.x, "y": pose.position.y, "yaw": yaw}


def _check(level, detail):
    return {"level": level, "detail": detail}


class LifecycleProbe:
    """异步查询生命周期节点状态，每次只保留一个待响应请求。"""

    def __init__(self, client):
        self.client = client
        self.request = None
        self.sent_at = 0.0
        self.status = _check("waiting", "等待生命周期状态")

    def update(self, now):
        """返回最近一次生命周期检查结果，并在需要时发起新查询。"""
        if not self.client.service_is_ready():
            self._drop_request()
            self.status = _check("waiting", "生命周期服务未发现")
            return self.status

        if self.request is not None:
            if self.request.done():
                error = self.request.exception()
                if error is not None:
                    self.status = _check("waiting", f"生命周期查询失败：{error}")
                else:
                    state = self.request.result().current_state
                    level = (
                        "ready" if state.id == State.PRIMARY_STATE_ACTIVE else "waiting"
                    )
                    self.status = _check(level, state.label)
                self.request = None
            elif now - self.sent_at >= LIFECYCLE_TIMEOUT_S:
                self._drop_request()
                self.status = _check("waiting", "生命周期查询超时")

        if self.request is None:
            self.request = self.client.call_async(GetState.Request())
            self.sent_at = now
        return self.status

    def _drop_request(self):
        if self.request is not None:
            self.client.remove_pending_request(self.request)
            self.request = None


class BrowserNavigation(Node):
    """在同一个 ROS 执行器中观测指定命名空间内的仿真节点。

    订阅全局 `/clock` 和 `/map`，以及 `robot_namespace` 下的
    `localization/state`、`tf` 和 `tf_static`。
    地图服务使用全局 `/map_server/get_state`，其他导航节点的生命周期服务和
    `navigate_to_pose` Action 使用机器人命名空间。设为 `/` 可观测根命名空间的机器人。

    `map_frame`、`odom_frame` 和 `base_frame` 分别指定地图、里程计和底盘坐标系。
    地图和定位消息应使用 `map_frame`。`port` 指定本地回环 HTTP 的监听端口。
    `field` 和 `robot` 选择验收规格，`allow_control` 控制是否接受执行和验收命令。
    `profile_share` 指向包含 `config/fields` 与 `config/robots` 的配置共享目录。
    `accept_executable` 由启动方指定为验收脚本的安装路径，允许控制时必填。
    运动命令要求仿真真值 `/sim/lidar_ground_truth` 与导航栅格均在线。
    """

    def __init__(self, web_dir, *, profile_share="", accept_executable=""):
        super().__init__("browser_nav")
        namespace = self.declare_parameter("robot_namespace", "/diesel/sentry").value
        self.prefix = namespace.rstrip("/")
        validate_namespace(self.prefix or "/")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        port = self.declare_parameter("port", 18777).value
        field_name = self.declare_parameter("field", "").value
        robot_name = self.declare_parameter("robot", "").value
        self.allow_control = self.declare_parameter("allow_control", True).value
        profile_dir = self.declare_parameter("profile_share", str(profile_share)).value
        accept_script = self.declare_parameter(
            "accept_executable", str(accept_executable)
        ).value
        if not profile_dir:
            raise ValueError("请通过 profile_share 指定仿真配置共享目录")
        if self.allow_control and not Path(accept_script).is_file():
            raise ValueError("请通过 accept_executable 指定已安装的验收脚本")
        self.session_id = uuid4().hex
        field = profile.load_field_named(profile_dir, field_name)
        robot = profile.load_robot_named(profile_dir, robot_name)
        self.base_frame = self.declare_parameter("base_frame", robot.base_frame).value
        self.lidar_pose = robot.lidar.pose
        self.a3_goal = dict(zip(("x", "y", "yaw"), field.goal))
        self.tunnel_rect = field.tunnel_rect
        self.acceptance = AcceptanceRun(
            accept_script, self.prefix or "/", field_name, robot_name
        )

        self.clock_seconds = None
        self.clock_stamp = None
        self.clock_progress_at = None
        self.localization = None
        self.localization_received_at = 0.0
        self.tf_buffer = Buffer()
        self.static_transforms = {}
        self.grid = None
        self.grid_json = None
        self.grid_revision = None
        self.grid_status = _check("waiting", f"等待 {MAP_TOPIC}")
        self.costmap = None
        self.truth = None
        self.truth_received_at = 0.0
        self.truth_trace = deque(maxlen=TRACE_POINTS)
        self.pose_trace = deque(maxlen=TRACE_POINTS)
        self.ready = False
        self.control_ready = False

        # 地图和定位发布端保留最后一份快照，供晚于仿真启动的订阅者读取。
        # KEEP_LAST 和 RELIABLE 是 QoSProfile 的默认值。
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_subscription = self._subscribe_map()
        self.create_subscription(
            ClockMessage, "/clock", self._on_clock, qos_profile_sensor_data
        )
        self.create_subscription(
            LocalizationState,
            f"{self.prefix}/localization/state",
            self._on_localization,
            latched,
        )
        self.create_subscription(
            PoseStamped,
            "/sim/lidar_ground_truth",
            self._on_truth,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            OccupancyGrid,
            f"{self.prefix}/global_costmap/costmap",
            self._on_costmap,
            latched,
        )

        # 检查 Nav2 实际订阅的 TF 话题。带命名空间时，经中继获取 TF（见 D28）。
        self.create_subscription(
            TFMessage, f"{self.prefix}/tf", self._on_tf, QoSProfile(depth=100)
        )
        self.create_subscription(
            TFMessage,
            f"{self.prefix}/tf_static",
            self._on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.probes = {
            name: LifecycleProbe(self.create_client(GetState, service))
            for name, service in {
                "map_server": "/map_server/get_state",
                "planner_server": f"{self.prefix}/planner_server/get_state",
                "controller_server": f"{self.prefix}/controller_server/get_state",
                "bt_navigator": f"{self.prefix}/bt_navigator/get_state",
            }.items()
        }
        self.action = ActionClient(
            self, NavigateToPose, f"{self.prefix}/navigate_to_pose"
        )
        self.planner = ActionClient(
            self, ComputePathToPose, f"{self.prefix}/compute_path_to_pose"
        )
        self.navigation = NavigationTask(self.planner, self.action, self.map_frame)
        scene = (
            BrowserScene(field.official_map, field.web_scene, self.map_frame)
            if field.web_scene is not None
            else None
        )
        self.server = BrowserServer(port, web_dir, scene)
        self._publish_snapshot()
        # 使用单调时钟，确保 /clock 尚未发布或仿真暂停时也能更新诊断。
        self.create_timer(
            UPDATE_INTERVAL_S,
            self._publish_snapshot,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.create_timer(
            0.05, self._dispatch, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

    def _subscribe_map(self):
        return self.create_subscription(
            OccupancyGrid,
            MAP_TOPIC,
            self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def _on_clock(self, message):
        seconds = _seconds(message.clock)
        if self.clock_seconds is not None and seconds < self.clock_seconds:
            self.localization = None
            self.clock_progress_at = None
            self.grid = self.grid_json = self.grid_revision = None
            self.grid_status = _check("waiting", f"等待 {MAP_TOPIC}")
            self.costmap = self.truth = None
            self.truth_trace.clear()
            self.pose_trace.clear()
            self.navigation.invalidate()
            self.acceptance.request_stop("仿真时钟回拨，验收已中止")
            # 重订阅持久话题，仍在运行的地图服务可以重放栅格，无需主动再发一帧。
            self.destroy_subscription(self.map_subscription)
            self.map_subscription = self._subscribe_map()
            self.tf_buffer.clear()
            for transform in self.static_transforms.values():
                self.tf_buffer.set_transform_static(transform, "browser_nav")
        elif self.clock_seconds is not None and seconds > self.clock_seconds:
            self.clock_progress_at = time.monotonic()
        self.clock_seconds = seconds
        self.clock_stamp = message.clock

    def _on_map(self, message):
        info = message.info
        origin = _planar_pose(info.origin)
        if (
            message.header.frame_id != self.map_frame
            or not info.width
            or not info.height
            or len(message.data) != info.width * info.height
            or not math.isfinite(info.resolution)
            or info.resolution <= 0
            or not all(map(math.isfinite, origin.values()))
        ):
            self._stop_tunnel_check_on_map_change()
            self.grid = self.grid_json = self.grid_revision = None
            self.navigation.invalidate()
            self.grid_status = _check("waiting", "地图帧名、尺寸、分辨率或原点无效")
            return

        grid = {
            "frame": message.header.frame_id,
            "width": info.width,
            "height": info.height,
            "resolution": info.resolution,
            "origin": origin,
            "cells": list(message.data),
        }
        if grid != self.grid:
            self._stop_tunnel_check_on_map_change()
            self.navigation.invalidate()
            self.costmap = None
            self.truth_trace.clear()
            self.pose_trace.clear()
            self.grid = grid
            self.grid_revision = uuid4().hex
            self.grid_json = json.dumps(
                {**grid, "revision": self.grid_revision}, separators=(",", ":")
            ).encode()
        self.grid_status = _check(
            "ready", f"{info.width} × {info.height} · {self.map_frame}"
        )

    def _stop_tunnel_check_on_map_change(self):
        if (
            self.grid is not None
            and self.acceptance.busy
            and self.acceptance.run["check"] == "a3"
        ):
            self.acceptance.request_stop("导航地图发生变化，穿隧道验收已中止")

    def _on_costmap(self, message):
        self.costmap = message

    def _costmap_status(self):
        message, grid = self.costmap, self.grid
        if (
            message is not None
            and grid is not None
            and self._fresh(message.header.stamp)
        ):
            info = message.info
            origin = _planar_pose(info.origin)
            if (
                message.header.frame_id == grid["frame"]
                and info.width == grid["width"]
                and info.height == grid["height"]
                and math.isclose(info.resolution, grid["resolution"], abs_tol=1e-6)
                and all(
                    math.isclose(origin[key], value, abs_tol=1e-6)
                    for key, value in grid["origin"].items()
                )
            ):
                return _check("ready", "全局代价地图与导航栅格几何一致")
        return _check("waiting", "等待全局代价地图接收导航栅格")

    def _on_truth(self, message):
        try:
            stamp, x, y, yaw = experiment_eval.stamped_base_truth(
                message, self.lidar_pose, previous=self.truth[0] if self.truth else None
            )
        except experiment_eval.ContractError:
            return
        self.truth = stamp, {"x": x, "y": y, "yaw": yaw}
        self.truth_received_at = time.monotonic()

    @staticmethod
    def _record_trace(trace, stamp, pose):
        if not trace or stamp - trace[-1][0] >= TRACE_INTERVAL_S:
            trace.append((stamp, pose["x"], pose["y"]))

    def _on_localization(self, message):
        self.localization = message
        self.localization_received_at = time.monotonic()

    def _on_tf(self, message):
        for transform in message.transforms:
            self.tf_buffer.set_transform(transform, "browser_nav")

    def _on_tf_static(self, message):
        for transform in message.transforms:
            self.static_transforms[transform.child_frame_id] = transform
            self.tf_buffer.set_transform_static(transform, "browser_nav")

    def _localization_status(self, now, clock_ready):
        msg = self.localization
        if msg is None:
            return _check("waiting", f"等待 {self.prefix}/localization/state"), None

        name = {
            LocalizationState.STATE_INITIALIZING: "INITIALIZING",
            LocalizationState.STATE_OK: "OK",
            LocalizationState.STATE_DEGRADED: "DEGRADED",
            LocalizationState.STATE_LOST: "LOST",
        }.get(msg.state, str(msg.state))
        detail = f"{name} · {msg.reason}" if msg.reason else name
        if not msg.pose_valid:
            return _check("waiting", f"{detail} · 位姿无效"), None
        if now - self.localization_received_at > WALL_STALE_S or not self._fresh(
            msg.header.stamp
        ):
            return _check("waiting", f"{detail} · 定位状态已过期"), None
        if not clock_ready:
            return _check("waiting", f"{detail} · 等待仿真时钟"), None
        pose = _planar_pose(msg.pose.pose)
        if msg.header.frame_id != self.map_frame or not all(
            map(math.isfinite, pose.values())
        ):
            return _check("waiting", f"{detail} · 位姿帧名或坐标无效"), None
        return _check("ready" if name == "OK" else "warning", detail), pose

    def _fresh(self, stamp):
        seconds = _seconds(stamp)
        return (
            self.clock_seconds is not None
            and seconds > 0
            and abs(self.clock_seconds - seconds) <= SIM_STALE_S
        )

    def _tf_status(self, clock_ready):
        for parent, child in (
            (self.map_frame, self.odom_frame),
            (self.odom_frame, self.base_frame),
        ):
            try:
                transform = self.tf_buffer.lookup_transform(parent, child, Time())
            except TransformException:
                return _check(
                    "waiting", f"{parent} → {child} 不可用（{self.prefix}/tf）"
                )
            if not self._fresh(transform.header.stamp):
                return _check("waiting", f"{parent} → {child} 已过期")
        if not clock_ready:
            return _check("waiting", "等待仿真时钟")
        # 两段 TF 的样本各自有效时，仍需确认有可查询的共同时间点。
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except TransformException:
            return _check(
                "waiting", f"{self.map_frame} → {self.base_frame} 无法在同一时刻查询"
            )
        if not self._fresh(transform.header.stamp):
            return _check("waiting", f"{self.map_frame} → {self.base_frame} 整链已过期")
        return _check(
            "ready", f"{self.map_frame} → {self.odom_frame} → {self.base_frame}"
        )

    def _publish_snapshot(self):
        now = time.monotonic()
        clock_ready = (
            self.clock_progress_at is not None
            and now - self.clock_progress_at <= WALL_STALE_S
        )
        if clock_ready:
            clock = _check("ready", f"/clock · {self.clock_seconds:.1f} s")
        elif self.clock_seconds is None:
            clock = _check("waiting", "等待 /clock")
        else:
            clock = _check("waiting", "/clock 未推进，仿真可能暂停或断开")
        localization, pose = self._localization_status(now, clock_ready)
        if pose is not None:
            self._record_trace(
                self.pose_trace, _seconds(self.localization.header.stamp), pose
            )
        truth_pose = None
        if self.truth and clock_ready:
            stamp, truth = self.truth
            if (
                abs(self.clock_seconds - stamp) <= SIM_STALE_S
                and now - self.truth_received_at <= WALL_STALE_S
            ):
                truth_pose = truth
                self._record_trace(self.truth_trace, stamp, truth)
        in_bounds = (
            self.grid is not None
            and pose is not None
            and map_cell(self.grid, pose["x"], pose["y"]) is not None
        )
        checks = {
            "clock": clock,
            "map": self.grid_status,
            "costmap": self._costmap_status(),
            "localization": localization,
            "pose_bounds": _check(
                "ready" if in_bounds else "waiting",
                "定位位姿在地图内" if in_bounds else "等待地图内有效位姿",
            ),
            "truth": _check(
                "ready" if truth_pose else "waiting",
                "Gazebo 物理真值" if truth_pose else "等待同戳物理真值",
            ),
            "tf": self._tf_status(clock_ready),
            **{name: probe.update(now) for name, probe in self.probes.items()},
            "action": (
                _check("ready", f"{self.prefix}/navigate_to_pose")
                if self.action.server_is_ready()
                else _check("waiting", f"等待 {self.prefix}/navigate_to_pose")
            ),
        }
        self.acceptance.update()
        self.ready = all(check["level"] == "ready" for check in checks.values())
        self.control_ready = self.allow_control and self.ready
        state = {
            "session_id": self.session_id,
            "namespace": self.prefix or "/",
            "map_revision": self.grid_revision if self.grid is not None else None,
            "pose": pose,
            "truth_pose": truth_pose,
            "pose_trace": [row[1:] for row in self.pose_trace],
            "truth_trace": [row[1:] for row in self.truth_trace],
            "checks": checks,
            "ready": self.ready,
            "control_ready": self.control_ready,
            "allow_control": self.allow_control,
            "task": self.navigation.task,
            "task_busy": self.navigation.busy,
            "acceptance": self.acceptance.run,
            "a3_goal": self.a3_goal,
            "tunnel_rect": self.tunnel_rect,
        }
        self.server.publish(json.dumps(state, allow_nan=False).encode(), self.grid_json)

    def _dispatch(self):
        try:
            path, data, reply = self.server.commands.get_nowait()
        except Empty:
            return
        if not reply.set_running_or_notify_cancel():
            return
        self._publish_snapshot()
        try:
            response = self._command(path, data)
        except ValueError as error:
            reply.set_result((409, {"error": str(error)}))
        else:
            self._publish_snapshot()
            reply.set_result((202, response))

    def _command(self, path, data):
        if not self.allow_control:
            raise ValueError("当前会话为只读")
        if path == "/api/goal/cancel":
            self.navigation.cancel(data.get("task_id"))
            return {"ok": True}
        if path == "/api/test/start":
            if self.navigation.busy:
                raise ValueError("先结束当前导航任务再启动验收")
            if data.get("check") == "a3" and not self.control_ready:
                raise ValueError("穿隧道验收需要就绪的地图、定位与仿真真值")
            self.acceptance.start(data.get("check"))
            if data.get("check") == "a3":
                self.navigation.invalidate()
            return {"ok": True}
        if self.acceptance.busy:
            raise ValueError("请等待验收进程结束")
        if not self.control_ready:
            raise ValueError("导航尚未就绪或机器人位姿在地图范围外，请查看诊断")
        if data.get("map_revision") != self.grid_revision:
            raise ValueError("地图版本已变化，请刷新后重新预览")
        if path == "/api/goal/preview":
            target = validated_target(self.grid, data)
            task_id = self.navigation.preview(
                target, self.grid_revision, self.clock_stamp
            )
            return {"task_id": task_id}
        if path == "/api/goal/execute":
            self.navigation.execute(
                data.get("task_id"), self.grid_revision, self.clock_stamp
            )
            return {"ok": True}
        raise ValueError("未知操作")


def main(*, profile_share="", accept_executable=""):
    """启动 ROS 观测节点并提供快照，直到进程收到停止信号。"""
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = Event()
    signal.signal(signal.SIGINT, lambda _number, _frame: stopping.set())
    signal.signal(signal.SIGTERM, lambda _number, _frame: stopping.set())
    node = None
    try:
        web_dir = Path(get_package_share_directory("diesel_simulation_web")) / "web"
        node = BrowserNavigation(
            web_dir, profile_share=profile_share, accept_executable=accept_executable
        )
        server = node.server
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        node.get_logger().info(
            f"浏览器导航观测：http://localhost:{server.server_port}/"
        )
        try:
            while not stopping.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.allow_control = False
            server.shutdown()
            thread.join()
            server.server_close()
            node.acceptance.stop()
            node.navigation.invalidate()
            deadline = time.monotonic() + 3.0
            while node.navigation.busy and rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
