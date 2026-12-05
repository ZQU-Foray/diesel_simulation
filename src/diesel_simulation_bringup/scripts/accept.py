#!/usr/bin/env python3
# Copyright 2026 ZQU-Foray
#
# 运行时验收脚本：把 README §1 的 A2/A3/A6 判据从「人肉看话题」变成「一条命令出回执」。
#
# 为什么放进包里（decision.md D18）：判据要能被 CI 之外的任何人重跑；仓根的 `scripts/ci/`
# 只放纯标准库的仓级门禁（tree.md 有约束），所以运行时验收脚本装在 `lib/<pkg>/` 下，
# 与 sim_up.sh 同一条安装路径。
#
# 三个子命令都只打印单行 key=value，便于贴进 plan.md / decision.md 的回执：
#   ready  等整链就绪：/livox/lidar 首帧、<ns>/localization/state 首次 pose_valid、
#          bt_navigator 与 controller_server 均 active
#   a2     定位精度保持（复刻 decision.md D13 的口径）
#   a3     Nav2 穿隧道可达：发 NavigateToPose 到隧道西侧，断言 SUCCEEDED 且轨迹采样点
#          落进隧道顶投影（decision.md D16 的判定口径）
#   link   虚拟下位机链路（README A11）：握手进 Active、固件状态帧持续到达、无帧错误，
#          需要时再断言「停掉一端后 500 ms 内判活失败」
#   pio    里程计漂移量具（decision.md D31）：静止 → 直行 → 停止三段，量 point_lio 的
#          /aft_mapped_to_init 相对真值的**位移**误差。--passive 时不发 cmd_vel，
#          只旁路观测（配合 a3 跑，用来分清「里程计漂了」还是「先验图配准漂了」）。
#
# 真值取插件在采样时发布的 /sim/lidar_ground_truth（world 系 = map 系）；
# 零戳/错帧或取不到真值时标 ground_truth=none 并判失败，绝不用接收时 /clock。

import argparse
import math
import signal
import sys
import time
from collections import deque

import rclpy
from ament_index_python.packages import get_package_share_directory
from diesel_localization_ros.msg import LocalizationState
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.utilities import remove_ros_args
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

try:
    # D32：/livox/lidar 现在是 Livox 插件直发的 CustomMsg。只有 livox 子命令需要它；
    # 裸容器（CI build-ros2）没有 livox_ros_driver2，导入失败时置 None，其余子命令不受影响。
    from livox_ros_driver2.msg import CustomMsg
except ImportError:
    CustomMsg = None
from tf2_ros import Buffer, TransformListener

from diesel_sim_tools import bridge as bridge_contract
from diesel_sim_tools import experiment_eval, lio_eval
from diesel_sim_tools import profile as sim_profile

# 隧道窗口、A3 目标点与真值帧名来自场地/机器人规格（config/fields、config/robots，D29）。
# 它们属于**装配输入**（世界几何、出发点、模型名），不是被测实现的定位/导航参数：验收脚本
# 仍然独立于 diesel_localization 与 nav2 的配置，只是与启动仿真共用同一份规格——这样换场地
# 后不会出现「launch 换了、验收还在量旧场地」的静默错判。

# 判据阈值（decision.md D13/D16）
A2_FIRST_OK_DEADLINE_S = 10.0
A2_MAX_XY_ERR_M = 0.30
A2_MAX_YAW_ERR_DEG = 5.0

# 轨迹采样率：5 Hz 足以在 0.8 m 宽、1.0 m/s 上限的隧道里取到多个点（穿过 0.35 m 金属顶
# 投影段约 0.35–0.5 s，至少 2 个采样点）
TRACE_HZ = 5.0

# pio 的漂移判据（decision.md D31 的实测标定，不是拍脑袋）：
# 同一条 5.77 m 直行，现状（timestamp_unit: 2，curvature≈0）量到 max_xy_err=0.028 m、
# max_yaw=0.096°；把单位改成 0（按秒解释、伪造 0.1 s 扫掠）则变成 0.104 m / 1.29°。
# 门限取在两者之间：0.05 m 给现状约 1.8 倍余量，同时**必须**拦住那个有害的「修复」。
PIO_MAX_XY_ERR_M = 0.05
PIO_MAX_YAW_ERR_DEG = 0.5

# 静止段与停止段各 3 s：point_lio 10 Hz，3 s 有 ~30 帧，足够把「起步前的稳态」和
# 「刹停后的回弹」与运动段分开——混在一起会把刹停过冲算进运动漂移。
PIO_SETTLE_S = 3.0
PIO_STOP_S = 3.0

# 20 Hz 发 cmd_vel：gz 的 cmd_vel 订阅端按最新值积分，10 Hz 会让速度呈阶梯，
# 起步瞬间的加速度尖峰污染 IMU；20 Hz 是上游 mcu 过渡桥的状态帧量级，够用且不刷屏。
PIO_CMD_HZ = 20.0

# 下位机链路的判据（README A10/A11）
# 判活门限 500 ms 是 robolink v0.2 的规格值；上位机状态机按 20 ms 循环采样，
# 所以检出延迟允许比门限多两个循环（40 ms）的量化误差。
LINK_TIMEOUT_MS = 500.0
LINK_DETECT_SLACK_MS = 40.0

# 固件状态帧的名义周期是 5 ms（200 Hz）。留 10 倍余量：只要还在流，就不该低于这个值；
# 低于它说明状态帧断流（固件卡死或被挡住），而 link_state 可能还没超时。
LINK_MIN_STATUS_HZ = 20.0

# 进 Active 的那一刻，过渡桥刚跨过一个统计窗口，上报的 status_hz 还可能是 0（它统计的是
# 「上一个发布周期里新到的帧数」）。所以采样前留一个窗口的预热，预热里的 0 不算断流；
# 预热之后仍然为 0 就是真的断流。
LINK_WARMUP_S = 1.0

# Livox 非重复扫描的判据（README A13，decision.md D32）。
# 采样率口径（D32 对原 A3 的修正）：插件每帧按官方角度表采 LIVOX_DIRS_PER_FRAME 个方向，
# 实际出点数由环境命中决定（rmul_2027 墙低、只有低俯仰打墙，命中约 10%）——所以量的是
# 「采样率 200k 方向/s @ 10Hz」，不是「出点 200k/s」。出点数随场地变，不作为判据。
LIVOX_FRAME_HZ = 10.0  # 名义帧率（Mid-360 出点率，Livox 手册）
LIVOX_FRAME_HZ_TOL = 1.5  # 帧率容差；用仿真时间戳量，RTF 略低于 1 不影响
LIVOX_DIRS_PER_FRAME = 20000  # 每帧采样方向数 = 200k 方向/s ÷ 10Hz
LIVOX_POINT_INTERVAL_NS = 5000  # 200k 方向/s ⇒ 每方向 5µs（插件 offset_time 步长）
LIVOX_FRAME_SPAN_NS = int(1e8)  # 一帧 0.1s = 1e8 ns（offset_time 的上界）
LIVOX_NOVELTY_MIN = 0.5  # 非重复判据：跨帧新方向占比下限（规则网格重复图案会趋近 0）


def log_kv(prefix="", **fields):
    """单行 key=value 输出。

    值里含空格时加引号：`reason` 这类字段本身就是一句话（`map unavailable: manifest
    missing`），不加引号会把后面每个单词都变成看起来像 key 的碎片，读日志时更难判断。
    """
    body = " ".join(
        (
            f'{key}="{value}"'
            if isinstance(value, str) and " " in value
            else f"{key}={value}"
        )
        for key, value in fields.items()
    )
    print(f"{prefix}{body}".strip(), flush=True)


def yaw_of(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def lifecycle_state_name(node, service_name):
    """查生命周期节点当前状态，返回小写名字（active / inactive / …）与原始 id。"""
    client = node.create_client(GetState, service_name)
    if not client.wait_for_service(timeout_sec=1.0):
        return None, None
    future = client.call_async(GetState.Request())
    deadline = time.monotonic() + 2.0
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not future.done():
        return None, None
    state = future.result().current_state
    names = {
        LifecycleState.PRIMARY_STATE_UNKNOWN: "unknown",
        LifecycleState.PRIMARY_STATE_UNCONFIGURED: "unconfigured",
        LifecycleState.PRIMARY_STATE_INACTIVE: "inactive",
        LifecycleState.PRIMARY_STATE_ACTIVE: "active",
        LifecycleState.PRIMARY_STATE_FINALIZED: "finalized",
    }
    return names.get(state.id, f"id{state.id}"), state.id


class AcceptNode(Node):
    """一次采集/验收用的节点：默认只订阅（a3 发导航目标、pio 发 cmd_vel）。"""

    def __init__(self, args, field, robot, endpoints):
        super().__init__("accept")
        self.args = args
        # 固定外参取唯一装配规格，不能从当前定位估计拟合真值。
        self.lidar_pose = robot.lidar.pose
        # 派生导航图里隧道开放段的投影（与 map/nav2 的派生口径、test/test_nav_map.py 一致）
        self.tunnel_rect = field.tunnel_rect
        # 桥接契约的 ROS 侧端点（README §1 A9 自检用）
        self.endpoints = endpoints
        self.lidar_frames = 0
        self.state_msg = None
        self.state_ok_seen = False
        self.last_state = None
        self.last_reason = ""
        self.truth = None
        self.truth_frame = None
        self.truth_count = 0
        self.last_truth_stamp = None
        # 真值轨迹与仿真时钟：pio/a3 要把真值插值到被测消息自己的 stamp（D31）
        self.truth_track = lio_eval.TruthTrack()
        self.truth_timebase = None
        self.sim_clock = None
        # point_lio 的里程计（camera_init→body，戳取 lidar_end_time）
        self.odom = None
        self.odom_frames = 0
        # 下位机链路的状态行（diesel_sim_mcu 每秒/每 100 ms 发一行 key=value 文本）
        self.link_status = None
        self.link_updates = 0

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        # D32：/livox/lidar 现在是 Livox 插件直发的 CustomMsg。就绪检查只需「雷达在出帧」，
        # 改订插件同帧发布的 PointCloud2 流 /livox/lidar_points——它处处可导入、不依赖
        # livox_ros_driver2，裸容器里 ready 也能跑；两路同帧发布，语义等价。
        self.create_subscription(
            PointCloud2, "/livox/lidar_points", self._on_lidar, sensor_qos
        )
        # 定位与 Nav2 都用相对名，全名由 namespace 决定（计划文档 §1.5）。
        self.namespace = args.namespace.rstrip("/")
        state_topic = f"{self.namespace}/localization/state"
        self.state_topic = state_topic
        self.create_subscription(LocalizationState, state_topic, self._on_state, 10)
        self.create_subscription(
            PoseStamped, "/sim/lidar_ground_truth", self._on_lidar_truth, sensor_qos
        )
        self.create_subscription(Clock, "/clock", self._on_clock, sensor_qos)
        # point_lio 发的是**绝对名** aft_mapped_to_init（laserMapping.cpp:390），
        # 不吃 namespace，所以这里不能拼 self.namespace。
        self.odom_topic = args.odom_topic
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, sensor_qos)
        self.link_topic = f"{self.namespace}/mcu_link/status"
        self.create_subscription(String, self.link_topic, self._on_link_status, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_lidar(self, _msg):
        self.lidar_frames += 1

    def _on_clock(self, msg):
        self.sim_clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = msg.pose.pose
        self.odom = (
            stamp,
            pose.position.x,
            pose.position.y,
            yaw_of(pose.orientation),
        )
        self.odom_frames += 1

    def _on_link_status(self, msg):
        """解析过渡桥的状态行：`link_state=Active hello_rtt_ms=20 status_frames=…`。

        解析而不是字符串匹配，是因为验收要拿 `drop_detect_ms` 这类数值做断言
        （README A11 的 500 ms 判据），只认子串会让「链路断了但延迟 3 s」也算通过。
        """
        fields = {}
        for token in msg.data.split():
            key, sep, value = token.partition("=")
            if sep:
                fields[key] = value
        self.link_status = fields
        self.link_updates += 1

    def _on_state(self, msg):
        self.state_msg = msg
        names = {
            LocalizationState.STATE_INITIALIZING: "INITIALIZING",
            LocalizationState.STATE_OK: "OK",
            LocalizationState.STATE_DEGRADED: "DEGRADED",
            LocalizationState.STATE_LOST: "LOST",
        }
        self.last_state = names.get(msg.state, str(msg.state))
        # 只印状态数字时，现场看到的永远是「last_state=LOST」而不知道 LOST 的成因
        # （地图没加载、TF 查不到、配准没对应、里程计断流都长一个样）。审计 L8 就是这么
        # 卡住的：最后靠翻 localization_node 日志才发现缺的是 body 帧。
        self.last_reason = getattr(msg, "reason", "") or ""
        if msg.state == LocalizationState.STATE_OK and msg.pose_valid:
            self.state_ok_seen = True

    def _on_lidar_truth(self, msg):
        """只接收同一 Livox 扫描时刻的物理真值，转换到 base_footprint。"""
        try:
            stamp, x, y, yaw = experiment_eval.stamped_base_truth(
                msg, self.lidar_pose, previous=self.last_truth_stamp
            )
        except experiment_eval.ContractError:
            return
        if self.truth_track.push(stamp, x, y, yaw):
            self.last_truth_stamp = stamp
            self.truth = (x, y, yaw)
            self.truth_count += 1
            self.truth_frame = "front_mid360:map/base_footprint"
            self.truth_timebase = "lidar_acquisition_header"

    def truth_at(self, stamp):
        """真值插值到给定 stamp；取不到返回 None（绝不外推、绝不退回最新值）。"""
        if stamp is None or stamp <= 0.0:
            return None
        return self.truth_track.at(stamp)

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def tf_pose(self, target="base_footprint", source="map"):
        """查 map→base_footprint，返回 (x, y, yaw) 或 None。"""
        try:
            stamped = self.tf_buffer.lookup_transform(
                target, source, rclpy.time.Time(), rclpy.time.Duration(seconds=0.1)
            )
        except Exception:  # noqa: BLE001 - 查不到 TF 是正常状态，不是错误分支
            return None
        translation = stamped.transform.translation
        return translation.x, translation.y, yaw_of(stamped.transform.rotation)

    def truth_pose(self):
        """Latest validated planar physics truth, or None if none has arrived."""
        return self.truth


def wait_ready(node, deadline_s):
    """等整链就绪，返回 (ok, 分段耗时 dict)。分段按事件首次发生的时间计。"""
    start = time.monotonic()
    marks = {}
    lifecycle_checked = {}
    while time.monotonic() - start < deadline_s and not getattr(
        node, "stop_requested", False
    ):
        rclpy.spin_once(node, timeout_sec=0.05)
        elapsed = time.monotonic() - start

        if "lidar_s" not in marks and node.lidar_frames > 0:
            marks["lidar_s"] = round(elapsed, 2)
        if "localization_s" not in marks and node.state_ok_seen:
            marks["localization_s"] = round(elapsed, 2)

        # 生命周期查询要等节点起来，别每一轮都打服务调用
        if "bt_navigator" not in marks and "localization_s" in marks:
            # Nav2 整栈在 /diesel/<robot> 下（计划文档 §1.5），lifecycle 服务随之搬家
            name, state_id = lifecycle_state_name(
                node, f"{node.namespace}/bt_navigator/get_state"
            )
            lifecycle_checked["bt_navigator"] = name
            if state_id == LifecycleState.PRIMARY_STATE_ACTIVE:
                marks["bt_navigator"] = round(elapsed, 2)
        if "controller_server" not in marks and "localization_s" in marks:
            name, state_id = lifecycle_state_name(
                node, f"{node.namespace}/controller_server/get_state"
            )
            lifecycle_checked["controller_server"] = name
            if state_id == LifecycleState.PRIMARY_STATE_ACTIVE:
                marks["controller_server"] = round(elapsed, 2)

        if len(marks) == 4:
            return True, marks, lifecycle_checked

    return False, marks, lifecycle_checked


def contract_missing(node, timeout=3.0):
    """A9：逐条检查契约条目在 ROS 侧有没有对端。

    `gz2ros` 条目要有**发布者**（数据真的从仿真出来了），`ros2gz` 条目要有**订阅者**
    （指令真的进了仿真）。少一条就说明那条桥没建起来或话题名对不上——症状是「整链看着
    都在跑，但某个传感器/指令永远是空的」，比节点崩溃更难发现，所以让它在这里报出来。
    端点表来自 config/bridge.yaml 的渲染结果，与 parameter_bridge 看到的是同一套话题名。
    """
    deadline = time.monotonic() + timeout

    while True:
        missing = []
        for entry_id, topic, direction, required in node.endpoints:
            if not required:
                continue
            peers = (
                node.get_publishers_info_by_topic(topic)
                if direction == "gz2ros"
                else node.get_subscriptions_info_by_topic(topic)
            )
            if not peers:
                missing.append((entry_id, topic, direction))
        # 桥节点刚起来时图上可能还没发现对端，留一点重试窗口
        if not missing or time.monotonic() >= deadline:
            return missing
        time.sleep(0.1)


def cmd_ready(node, args):
    ok, marks, lifecycle_checked = wait_ready(node, args.deadline)
    missing = contract_missing(node)
    for entry_id, topic, direction in missing:
        print(
            f"FAIL 桥接契约条目 {entry_id} 在 ROS 侧没有对端：{topic}"
            f"（{direction}；期望 {'发布者' if direction == 'gz2ros' else '订阅者'}）"
        )
    detail = {
        "ready_delay_s": marks.get("controller_server", "timeout"),
        "lidar_s": marks.get("lidar_s", "none"),
        "localization_s": marks.get("localization_s", "none"),
        "bt_navigator": lifecycle_checked.get("bt_navigator", "unknown"),
        "controller_server": lifecycle_checked.get("controller_server", "unknown"),
        "last_state": node.last_state or "none",
        "state_reason": node.last_reason or "none",
        "bridge_missing": ",".join(item[0] for item in missing) or "none",
    }
    if ok and not missing:
        log_kv("ready=PASS ", **detail)
        return 0
    log_kv("ready=FAIL ", **detail)
    return 1


def cmd_a2(node, args):
    """A2：定位精度与健康状态保持（decision.md D13 的口径）。"""
    start = time.monotonic()
    first_ok_delay = None
    samples = 0
    lost = 0
    max_xy_err = 0.0
    max_yaw_err_deg = 0.0
    truth_used = 0
    while time.monotonic() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        if (
            not node.state_ok_seen
            and first_ok_delay is None
            and node.state_msg is not None
            and node.state_msg.pose_valid
        ):
            first_ok_delay = time.monotonic() - start
        if node.last_state == "LOST":
            lost += 1
        message = node.state_msg
        if message is None or not message.pose_valid:
            continue
        samples += 1
        # a2 是**静止保持**，速度为 0，处理延迟乘速度仍是 0，所以这里可以直接用
        # 最新真值；运动场景一律走 pio 的时间对齐口径（D31）。
        truth = node.truth_pose()
        if truth is None:
            continue
        truth_used += 1
        pose = message.pose.pose
        xy_err = math.hypot(pose.position.x - truth[0], pose.position.y - truth[1])
        yaw_err = abs(math.degrees(angle_diff(yaw_of(pose.orientation), truth[2])))
        max_xy_err = max(max_xy_err, xy_err)
        max_yaw_err_deg = max(max_yaw_err_deg, yaw_err)

    if first_ok_delay is None and node.state_ok_seen:
        first_ok_delay = 0.0
    detail = {
        "samples": samples,
        "first_ok_delay": (
            f"{first_ok_delay:.2f}" if first_ok_delay is not None else "none"
        ),
        "max_xy_err": f"{max_xy_err:.3f}" if truth_used else "none",
        "max_yaw": f"{max_yaw_err_deg:.3f}" if truth_used else "none",
        "last_state": node.last_state or "none",
        "lost": lost,
        "ground_truth": node.truth_frame or "none",
    }
    ok = (
        samples > 0
        and truth_used > 0
        and first_ok_delay is not None
        and first_ok_delay <= A2_FIRST_OK_DEADLINE_S
        and max_xy_err < A2_MAX_XY_ERR_M
        and max_yaw_err_deg < A2_MAX_YAW_ERR_DEG
        and lost == 0
    )
    detail["verdict"] = "PASS" if ok else "FAIL"
    log_kv("a2 ", **detail)
    return 0 if ok else 1


def cmd_pio(node, args):
    """pio：point_lio 里程计漂移量具（decision.md D31）。

    静止 → 匀速直行 → 刹停三段，逐帧把真值插值到里程计自己的 stamp 再比**位移**。
    为什么不复用 a2：a2 是静止保持，量不到运动畸变；a3 依赖 Nav2，规划失败会掩盖
    里程计本身的表现。要判断「运动补偿到底有没有生效」，必须有一条不依赖 Nav2 的
    开环运动量具。

    --passive 时不发 cmd_vel，只旁路观测，用来在 a3 跑的同时分清「里程计漂了」
    还是「先验图配准漂了」。
    """
    ready_deadline = time.monotonic() + args.deadline
    ready = False
    while time.monotonic() < ready_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.odom is not None and len(node.truth_track) >= 2:
            ready = True
            break
    if not ready:
        log_kv(
            "pio ",
            result="NOT_READY",
            odom_frames=node.odom_frames,
            truth_samples=len(node.truth_track),
            verdict="FAIL",
        )
        return 1

    publisher = None
    if not args.passive:
        publisher = node.create_publisher(Twist, f"{node.namespace}/cmd_vel", 10)

    if args.passive:
        phases = [("observe", args.duration, 0.0, 0.0)]
    else:
        phases = [
            ("settle", args.settle, 0.0, 0.0),
            ("move", args.duration, args.speed, args.yaw_rate),
            ("stop", args.stop, 0.0, 0.0),
        ]

    evaluator = lio_eval.DriftEvaluator()
    pending = deque()
    unaligned = 0
    last_stamp = None

    def drain():
        nonlocal unaligned
        pairs, skipped = experiment_eval.drain_aligned_odometry(
            pending, node.truth_track
        )
        unaligned += skipped
        for phase, stamp, pose, truth, latency in pairs:
            evaluator.add(phase, stamp, pose, truth, latency=latency)

    try:
        for name, seconds, speed, yaw_rate in phases:
            twist = Twist()
            twist.linear.x = float(speed)
            twist.angular.z = float(yaw_rate)
            phase_end = time.monotonic() + seconds
            next_cmd = 0.0
            while time.monotonic() < phase_end:
                rclpy.spin_once(node, timeout_sec=0.01)
                now = time.monotonic()
                if publisher is not None and now >= next_cmd:
                    publisher.publish(twist)
                    next_cmd = now + 1.0 / PIO_CMD_HZ
                if node.odom is not None and node.odom[0] != last_stamp:
                    last_stamp = node.odom[0]
                    stamp, x, y, yaw = node.odom
                    latency = (
                        node.sim_clock - stamp if node.sim_clock is not None else None
                    )
                    pending.append((name, stamp, (x, y, yaw), latency))
                # 等下一帧真实扫描到来再插值，永不外推；保留 odom 原 phase。
                drain()
        # 不把关停前尚在传输途中的真值误当成永久缺失。仅等待已发的
        # 10 Hz 雷达两帧时间；仍未收到则作为未对齐样本如实计数。
        end = time.monotonic() + 0.25
        while pending and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            drain()
    finally:
        if publisher is not None:
            # 无论中途出什么事都要把车停住：留一个还在跑的 cmd_vel 会污染下一次验收
            stop = Twist()
            for _ in range(int(PIO_CMD_HZ / 2)):
                publisher.publish(stop)
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(1.0 / PIO_CMD_HZ)

    summary = evaluator.summary()
    move_key = "observe" if args.passive else "move"
    move = summary["phases"][move_key]
    detail = {
        "mode": "passive" if args.passive else "drive",
        "samples": summary["samples"],
        "unaligned": unaligned + len(pending),
        "odom_frames": node.odom_frames,
        "truth_path_m": f"{summary['truth_path_m']:.3f}",
        "truth_timebase": node.truth_timebase or "none",
        "ground_truth": node.truth_frame or "none",
    }
    for phase in ("settle", "move", "stop", "observe"):
        item = summary["phases"][phase]
        if item is None:
            continue
        detail[f"{phase}_max_xy_err"] = f"{item['max_xy_err']:.4f}"
        detail[f"{phase}_max_yaw"] = f"{item['max_yaw_err_deg']:.3f}"
        if "max_latency_s" in item:
            detail[f"{phase}_max_latency_s"] = f"{item['max_latency_s']:.3f}"

    # 车没真的走起来（撞墙 / 桥没接上）时，误差小是假象，必须判失败而不是报喜。
    moved_enough = summary["truth_path_m"] >= args.min_path
    ok = (
        move is not None
        and moved_enough
        and move["max_xy_err"] <= PIO_MAX_XY_ERR_M
        and move["max_yaw_err_deg"] <= PIO_MAX_YAW_ERR_DEG
    )
    if move is None:
        detail["result"] = "NO_ALIGNED_SAMPLE"
    elif not moved_enough:
        detail["result"] = "ROBOT_DID_NOT_MOVE"
    else:
        detail["result"] = "MEASURED"
    detail["verdict"] = "PASS" if ok else "FAIL"
    log_kv("pio ", **detail)
    return 0 if ok else 1


def _as_float(fields, key):
    """从状态行里取浮点；缺失或 `none` 返回 None（不把未知当 0）。"""
    value = fields.get(key)
    if value is None or value == "none":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def cmd_link(node, args):
    """A11：虚拟下位机链路可用性。

    判据（README A11）：
      * 握手在 `--deadline` 内进 `Active`（`link_state=Active` 且 `hello_rtt_ms` 有值）；
      * 固件状态帧持续到达，速率不低于 `LINK_MIN_STATUS_HZ`；
      * `frame_errors` 为 0（坏帧说明虚拟 CDC 在改字节或线路不稳）；
      * 给了 `--expect-drop` 时：链路必须真的掉到非 Active，且过渡桥上报的
        `drop_detect_ms` ≤ 500 ms + 两个循环的量化误差。

    `--expect-drop` 用来说明「现在请把一端停掉」：脚本在采样窗口里等这个事件，
    由人来停（这是验收，不是自动化压测），停不下来就是 FAIL——宁可不通过，
    也不能把「链路一直没断」当成「失联检测正常」。
    """
    deadline = time.monotonic() + args.deadline
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        status = node.link_status
        if status and status.get("link_state") == "Active":
            break
    status = node.link_status
    if not status or status.get("link_state") != "Active":
        log_kv(
            "link ",
            link_state=(status or {}).get("link_state", "none"),
            hello_rtt_ms=(status or {}).get("hello_rtt_ms", "none"),
            status_hz="none",
            frame_errors=(status or {}).get("frame_errors", "none"),
            topic=node.link_topic,
            verdict="FAIL",
        )
        print(
            "FAIL 链路没进 Active：确认 firmware_sim 与 virtual_cdc 在跑、"
            "桥的 port 与 virtual_cdc 的 --host-link 是同一个路径",
            flush=True,
        )
        return 1

    hello_rtt = _as_float(status, "hello_rtt_ms")
    # 状态帧速率由过渡桥自己统计（它按主循环采样，比在验收侧估算准）：这里取最小值，
    # 采样窗口里只要有一拍断流就会被抓到。起点必须是 None 而不是握手那一拍的读数——
    # 那一拍可能正好是桥刚跨统计窗口的 0（见 LINK_WARMUP_S）。
    status_hz_seen = None
    starved = False
    zero_since = None
    start = time.monotonic()
    frame_errors = int(_as_float(status, "frame_errors") or 0)
    drop_detect = None
    dropped = False

    while time.monotonic() - start < args.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        current = node.link_status
        if not current:
            continue
        frame_errors = max(frame_errors, int(_as_float(current, "frame_errors") or 0))
        if current.get("link_state") != "Active":
            dropped = True
            reported = _as_float(current, "drop_detect_ms")
            if reported is not None:
                drop_detect = reported
            continue
        if time.monotonic() - start < LINK_WARMUP_S:
            continue
        # 断流/掉线之后 status_hz 必然是 0（链路没了就没有状态帧），那是预期结果而不是
        # 故障，所以只在 Active 的采样里取最小值——否则 --expect-drop 永远报「速率过低」。
        reported_hz = _as_float(current, "status_hz")
        if reported_hz is None:
            continue
        if reported_hz > 0.0:
            zero_since = None
            status_hz_seen = (
                reported_hz
                if status_hz_seen is None
                else min(status_hz_seen, reported_hz)
            )
            continue
        # 速率掉到 0 但链路还报 Active：这可能是「刚刚断流、判活门限还没到」的正常过渡
        # （500 ms 之内），也可能是真的卡死。只有持续超过门限才算故障——否则
        # --expect-drop 每次都会在掉线前那 500 ms 里量到一个 0。
        if zero_since is None:
            zero_since = time.monotonic()
        elif (time.monotonic() - zero_since) * 1000.0 > LINK_TIMEOUT_MS:
            starved = True

    status_hz = status_hz_seen if status_hz_seen is not None else 0.0

    problems = []
    if hello_rtt is None:
        problems.append("握手耗时没有上报（hello_rtt_ms=none）")
    if starved:
        problems.append(
            f"状态帧断流超过 {LINK_TIMEOUT_MS:.0f} ms 而链路仍报 Active（固件没发或没在解析）"
        )
    elif status_hz_seen is None:
        # 采样窗口里没抓到任何稳定期样本：要么断流来得比预热还早，要么链路根本没稳住。
        # 这时不能把 0 当成「测得速率 0」，否则报告会指向错误的原因。
        problems.append(
            "状态帧速率未测到（采样期没有覆盖到链路稳定期；把停一端的时间往后推，"
            f"或加长 --duration，预热窗口是 {LINK_WARMUP_S:.0f} s）"
        )
    elif status_hz_seen < LINK_MIN_STATUS_HZ:
        problems.append(
            f"状态帧速率 {status_hz:.1f} Hz 低于 {LINK_MIN_STATUS_HZ:.0f} Hz"
        )
    if frame_errors != 0:
        problems.append(f"出现 {frame_errors} 个坏帧")

    if args.expect_drop:
        if not dropped:
            problems.append("要求失联但链路一直保持 Active（一端没被停掉？）")
        elif drop_detect is None:
            problems.append("链路掉了，但过渡桥没有上报 drop_detect_ms")
        elif drop_detect > LINK_TIMEOUT_MS + LINK_DETECT_SLACK_MS:
            problems.append(
                f"失联检出 {drop_detect:.0f} ms 超过门限 "
                f"{LINK_TIMEOUT_MS:.0f}+{LINK_DETECT_SLACK_MS:.0f} ms"
            )

    detail = {
        "link_state": (node.link_status or status).get("link_state", "none"),
        "hello_rtt_ms": f"{hello_rtt:.0f}" if hello_rtt is not None else "none",
        "status_hz": f"{status_hz:.1f}",
        "frame_errors": frame_errors,
        "drop_detect_ms": f"{drop_detect:.0f}" if drop_detect is not None else "none",
        "topic": node.link_topic,
        "verdict": "FAIL" if problems else "PASS",
    }
    log_kv("link ", **detail)
    for problem in problems:
        print(f"FAIL {problem}", flush=True)
    return 1 if problems else 0


def cmd_a3(node, args):
    """A3：Nav2 必须穿隧道到达西侧目标点（decision.md D16 的判定口径）。"""
    ok, marks, _lifecycle_checked = wait_ready(node, args.deadline)
    if not ok:
        log_kv(
            "a3 ",
            result=(
                "CANCELED" if getattr(node, "stop_requested", False) else "NOT_READY"
            ),
            ready_delay_s=marks.get("controller_server", "timeout"),
            last_state=node.last_state or "none",
            verdict="FAIL",
        )
        return 1

    # 动作名同样在 namespace 里，否则 A2 会一直等不到服务器
    client = ActionClient(
        node, NavigateToPose, f"{args.namespace.rstrip('/')}/navigate_to_pose"
    )
    action_deadline = time.monotonic() + args.deadline
    while not client.server_is_ready() and time.monotonic() < action_deadline:
        if getattr(node, "stop_requested", False):
            log_kv("a3 ", result="CANCELED", verdict="FAIL")
            return 1
        rclpy.spin_once(node, timeout_sec=0.05)
    if not client.server_is_ready():
        log_kv("a3 ", result="NO_ACTION_SERVER", verdict="FAIL")
        return 1

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = args.x
    goal.pose.pose.position.y = args.y
    goal.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(args.yaw / 2.0)

    send_start = time.monotonic()
    goal_future = client.send_goal_async(goal)
    while not goal_future.done() and time.monotonic() - send_start < 20.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not goal_future.done():
        log_kv("a3 ", result="SEND_TIMEOUT", verdict="FAIL")
        return 1
    goal_handle = goal_future.result()
    if not goal_handle.accepted:
        log_kv("a3 ", result="REJECTED", verdict="FAIL")
        return 1

    result_future = goal_handle.get_result_async()
    trace = []
    max_xy_err = 0.0
    truth_used = 0
    truth_aligned = 0
    truth_fallback = 0
    next_sample = time.monotonic()
    while (
        not result_future.done()
        and not getattr(node, "stop_requested", False)
        and time.monotonic() - send_start < args.timeout
    ):
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        if now < next_sample:
            continue
        next_sample = now + 1.0 / TRACE_HZ
        pose = node.tf_pose()
        if pose is not None:
            trace.append((now - send_start, pose[0], pose[1]))
        message = node.state_msg
        if message is not None and message.pose_valid:
            # 真值插值到定位消息自己的 stamp：运动下「最新真值」比它超前一个处理
            # 延迟，直接相减会把延迟量成米级误差（D31）。取不到才退回最新真值，
            # 并单独计数——退回值含延迟，不能与对齐样本混为一谈。
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            truth = node.truth_at(stamp)
            if truth is not None:
                truth_aligned += 1
            else:
                truth = node.truth_pose()
                if truth is not None:
                    truth_fallback += 1
            if truth is not None:
                truth_used += 1
                max_xy_err = max(
                    max_xy_err,
                    math.hypot(
                        message.pose.pose.position.x - truth[0],
                        message.pose.pose.position.y - truth[1],
                    ),
                )

    timed_out = not result_future.done()
    if timed_out:
        # Browser shutdown uses SIGUSR1 so ROS remains alive long enough to cancel its goal.
        interrupted = getattr(node, "stop_requested", False)
        goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=5.0)
        result_name = "TIMEOUT"
        if interrupted:
            result_name = (
                "CANCELED"
                if result_future.done() and result_future.result().status == 5
                else "CANCEL_UNCONFIRMED"
            )
    else:
        status = result_future.result().status
        result_name = {
            4: "SUCCEEDED",
            5: "CANCELED",
            6: "ABORTED",
        }.get(status, f"status{status}")

    path_len = sum(
        math.hypot(trace[i][1] - trace[i - 1][1], trace[i][2] - trace[i - 1][2])
        for i in range(1, len(trace))
    )
    cross_samples = sum(
        1
        for _t, x, y in trace
        if node.tunnel_rect[0] <= x <= node.tunnel_rect[1]
        and node.tunnel_rect[2] <= y <= node.tunnel_rect[3]
    )
    elapsed = (
        (trace[-1][0] if trace else 0.0) if timed_out else time.monotonic() - send_start
    )

    ok = result_name == "SUCCEEDED" and cross_samples >= 1
    detail = {
        "result": result_name,
        "time_s": f"{elapsed:.2f}",
        "path_len_m": f"{path_len:.3f}",
        "cross_samples": cross_samples,
        "trace_samples": len(trace),
        "max_xy_err": f"{max_xy_err:.3f}" if truth_used else "none",
        "truth_aligned": truth_aligned,
        "truth_fallback": truth_fallback,
        "ground_truth": node.truth_frame or "none",
        "verdict": "PASS" if ok else "FAIL",
    }
    log_kv("a3 ", **detail)
    return 0 if ok else 1


def cmd_livox(node, args):
    """Livox 非重复扫描质量（README A13 / A1–A4，decision.md D32）。

    只订 /livox/lidar(CustomMsg) 采样，不改任何状态。量的是「采样率 200k 方向/s @10Hz」，
    不是「出点 200k/s」——实际出点数由环境命中决定（本场地约 10%），不作判据（D32 口径修正）。
    """
    if CustomMsg is None:
        log_kv(
            "livox ",
            verdict="FAIL",
            reason="livox_ros_driver2 不可用，无法量 CustomMsg",
        )
        return 1

    frames = []

    def on_msg(msg):
        frames.append(msg)

    qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=50,
    )
    sub = node.create_subscription(CustomMsg, "/livox/lidar", on_msg, qos)
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)

    if len(frames) < 3:
        log_kv("livox ", frames=len(frames), verdict="FAIL", reason="CustomMsg 帧不足")
        return 1

    # A3：帧率用 header.stamp 的仿真时间差（不用墙钟——软件 GL 下 RTF 可能略低于 1，
    # 但插件按仿真时间节拍，仿真时间戳仍是 10Hz）。
    stamps = [f.header.stamp.sec + f.header.stamp.nanosec * 1e-9 for f in frames]
    span = stamps[-1] - stamps[0]
    achieved_hz = (len(frames) - 1) / span if span > 0 else 0.0

    seen = set()
    total_points = 0
    monotonic_ok = True
    spacing_ok = True
    offset_max_ns = 0
    line_ok = True
    tag_ok = True
    count_ok = True
    for f in frames:
        pts = f.points
        if f.point_num != len(pts):
            count_ok = False
        prev_offset = -1
        for p in pts:
            total_points += 1
            # A2：帧内 offset_time 严格递增（插件按方向序号 i 赋 i*interval，命中子集保序）
            if p.offset_time <= prev_offset:
                monotonic_ok = False
            prev_offset = p.offset_time
            offset_max_ns = max(offset_max_ns, p.offset_time)
            # A3：offset_time 必须落在 5µs 网格上（插件按方向序号 i 赋 i*5000ns）。
            # 5µs 间隔 = 200k 方向/s 的采样率，这是直接可量的证据，不靠 offset_max 反推。
            if p.offset_time % LIVOX_POINT_INTERVAL_NS != 0:
                spacing_ok = False
            # A4：line∈[0,4)（4 发射器）、tag 高两位∈{0x00,0x10}（point_lio avia_handler 口径）
            if not (0 <= p.line < 4):
                line_ok = False
            if (p.tag & 0x30) not in (0x00, 0x10):
                tag_ok = False
            # A1：方向量化到 0.05° bin。插件按角度表方向出点（xyz=range*单位向量），
            # 重建方向即图案方向；非重复图案跨帧方向几乎全新，规则网格重复图案则趋近 0。
            az = math.atan2(p.y, p.x)
            el = math.atan2(p.z, math.hypot(p.x, p.y))
            seen.add((round(az / 0.000873), round(el / 0.000873)))

    novelty = len(seen) / total_points if total_points else 0.0
    # A2 覆盖：最大 offset 应接近一帧 0.1s（说明采满了 ~20000 方向），且不超过一帧。
    # 注意：高序号方向多朝上打空（miss 不进消息），offset_max 只反映最后「命中」的方向，
    # 会略低于 99.995ms——所以它只做覆盖下限 sanity，不用来反推采样率（D32 口径）。
    offset_cover_ok = 0.08 * LIVOX_FRAME_SPAN_NS <= offset_max_ns < LIVOX_FRAME_SPAN_NS
    # A3：帧率≈10Hz（仿真时间戳量）+ offset 落在 5µs 网格（=200k 方向/s）+ 帧内覆盖。
    # 采样率 = 每帧方向数(配置 20000) × 实测帧率；miss 不进消息，无法从命中点反推方向总数，
    # 故按配置 nominal 报，并标明。5µs 网格 + 10Hz 帧率本身已锁定 200k 方向/s。
    hz_ok = abs(achieved_hz - LIVOX_FRAME_HZ) <= LIVOX_FRAME_HZ_TOL
    nominal_sampling_rate = achieved_hz * LIVOX_DIRS_PER_FRAME
    a1_ok = novelty >= LIVOX_NOVELTY_MIN
    a2_ok = monotonic_ok and offset_cover_ok
    a3_ok = hz_ok and spacing_ok and offset_cover_ok
    a4_ok = line_ok and tag_ok and count_ok
    ok = a1_ok and a2_ok and a3_ok and a4_ok
    log_kv(
        "livox ",
        frames=len(frames),
        points=total_points,
        achieved_hz=f"{achieved_hz:.2f}",
        dirs_per_frame=LIVOX_DIRS_PER_FRAME,
        nominal_sampling_dirs_per_s=f"{nominal_sampling_rate:.0f}",
        offset_grid_ok="PASS" if spacing_ok else "FAIL",
        novelty=f"{novelty:.3f}",
        offset_max_ms=f"{offset_max_ns / 1e6:.2f}",
        a1_nonrepeat="PASS" if a1_ok else "FAIL",
        a2_offset="PASS" if a2_ok else "FAIL",
        a3_rate="PASS" if a3_ok else "FAIL",
        a4_msg="PASS" if a4_ok else "FAIL",
        verdict="PASS" if ok else "FAIL",
    )
    return 0 if ok else 1


def main(argv=None):
    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(
        description="A2/A3/A6 运行时验收（判据见 README §1 与 decision.md D13/D16）"
    )
    parser.add_argument(
        "--namespace",
        default="/diesel/sentry",
        help="定位节点所在的 ROS namespace（计划文档 §1.5，默认 /diesel/sentry）",
    )
    parser.add_argument(
        "--field",
        default="",
        help="config/fields/ 下的场地规格名（隧道窗口与 A3 目标点来源）；留空用唯一那份",
    )
    parser.add_argument(
        "--robot",
        default="",
        help="config/robots/ 下的机器人规格名（真值帧名的模型名来源）；留空用唯一那份",
    )
    parser.add_argument(
        "--odom-topic",
        default="/aft_mapped_to_init",
        help="被量的里程计话题（point_lio 发绝对名，默认 /aft_mapped_to_init）",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    ready = subparsers.add_parser("ready", help="等整链就绪")
    ready.add_argument("--deadline", type=float, default=300.0, help="最长等到多少秒")

    a2 = subparsers.add_parser("a2", help="定位精度保持")
    a2.add_argument("--duration", type=float, default=70.0, help="采样多少秒")

    a3 = subparsers.add_parser("a3", help="导航穿隧道可达")
    # 目标点默认取自场地规格（config/fields/<field>.yaml 的 acceptance.goal）：
    # 换场地后默认目标必须跟着换，否则量的是上一块场地。
    a3.add_argument("--x", type=float, default=None, help="目标 x（默认取场地规格）")
    a3.add_argument("--y", type=float, default=None, help="目标 y（默认取场地规格）")
    a3.add_argument(
        "--yaw", type=float, default=None, help="目标朝向（默认取场地规格）"
    )
    a3.add_argument("--deadline", type=float, default=300.0, help="等就绪的最长秒数")
    a3.add_argument("--timeout", type=float, default=240.0, help="单次导航的最长秒数")

    pio = subparsers.add_parser("pio", help="里程计漂移量具（D31）")
    pio.add_argument("--deadline", type=float, default=120.0, help="等数据到齐的秒数")
    # 默认 0.5 m/s × 12 s ≈ 6 m：rmul_2027 在 y≈2.0 有一条 x∈[0.2,7.2] 的干净走廊，
    # 6 m 走得完；y=4 那条只有 1.35 m 就撞墙，量出来的「小误差」是假象。
    pio.add_argument("--speed", type=float, default=0.5, help="直行速度 m/s")
    pio.add_argument("--duration", type=float, default=12.0, help="运动段秒数")
    pio.add_argument(
        "--yaw-rate", type=float, default=0.0, help="叠加的偏航角速度 rad/s"
    )
    pio.add_argument(
        "--settle", type=float, default=PIO_SETTLE_S, help="起步前静止秒数"
    )
    pio.add_argument("--stop", type=float, default=PIO_STOP_S, help="刹停后静止秒数")
    pio.add_argument(
        "--min-path",
        type=float,
        default=1.0,
        help="真值位移下限 m：低于它说明车没走起来（撞墙/桥没接），判 FAIL",
    )
    pio.add_argument(
        "--passive",
        action="store_true",
        help="不发 cmd_vel，只旁路观测（配合 a3 跑，分清里程计漂移与配准漂移）",
    )

    link = subparsers.add_parser("link", help="虚拟下位机链路（A11）")
    link.add_argument(
        "--deadline", type=float, default=60.0, help="等握手进 Active 的最长秒数"
    )
    link.add_argument("--duration", type=float, default=10.0, help="采样多少秒")
    link.add_argument(
        "--expect-drop",
        action="store_true",
        help="采样期要求链路真的掉线（配合人工停一端），并断言 500 ms 内检出",
    )

    livox = subparsers.add_parser(
        "livox", help="Livox 非重复扫描质量（A13 / A1–A4，D32）"
    )
    livox.add_argument(
        "--duration",
        type=float,
        default=3.0,
        help="采样多少秒（默认 3s≈30 帧，<40 帧表周期）",
    )

    args, ros_args = parser.parse_known_args(argv[1:])

    # 判据参数来自规格：场地（隧道窗口 / A3 目标点）与机器人（真值帧名的模型名）
    share_dir = get_package_share_directory("diesel_simulation_bringup")
    field = sim_profile.load_field_named(share_dir, args.field)
    robot = sim_profile.load_robot_named(share_dir, args.robot)
    entries = bridge_contract.load(bridge_contract.default_path(share_dir))
    endpoints = bridge_contract.ros_endpoints(
        entries, sim_profile.assembly_context(field, robot)
    )
    if args.command == "a3":
        args.x = field.goal[0] if args.x is None else args.x
        args.y = field.goal[1] if args.y is None else args.y
        args.yaw = field.goal[2] if args.yaw is None else args.yaw

    rclpy.init(args=remove_ros_args(ros_args))

    node = AcceptNode(args, field, robot, endpoints)
    try:
        if args.command == "ready":
            return cmd_ready(node, args)
        if args.command == "a2":
            return cmd_a2(node, args)
        if args.command == "link":
            return cmd_link(node, args)
        if args.command == "livox":
            return cmd_livox(node, args)
        if args.command == "pio":
            return cmd_pio(node, args)
        node.stop_requested = False
        previous_handler = signal.signal(
            signal.SIGUSR1,
            lambda _signum, _frame: setattr(node, "stop_requested", True),
        )
        try:
            return cmd_a3(node, args)
        finally:
            signal.signal(signal.SIGUSR1, previous_handler)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
