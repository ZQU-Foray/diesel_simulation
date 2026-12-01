#!/usr/bin/env python3
# Copyright 2026 ZQU-Foray
#
# rviz / gz GUI 配置的结构门禁（I11 起）：宿主即可跑，不需要 ROS、RViz 或 gazebo。
#
# 守两类静默故障：
#   1) 手写 .rviz 里的话题名打错 —— RViz 不会报错，只会让那个显示项永远没数据；
#   2) gui.config 里插件类名写错 —— gz 直接丢掉该面板，窗口里一声不响。
# 所以这里把「话题白名单」「必需显示项」「已有最小集不许被改动」写成断言。
# 3) Fixed Frame 指到不存在的帧 —— RViz 不报错，整屏都是空的。纯仿真链
#    （simulation.launch.py）里没有 `map`，只有机体系，所以 Fixed Frame 取
#    `front_mid360`（D40）；写回 `map` 会让只起仿真链的人看不到点云。
# 窗口真的开出来这件事只能在容器里取证，不在本文件的职责范围。

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG_DIR = Path(__file__).resolve().parents[1]
RVIZ_DIR = PKG_DIR / "rviz"

# 两份视图的 Fixed Frame：纯仿真链必然存在的雷达帧（D40）。`map` 只由定位/Nav2 链
# 发布，只起 simulation.launch.py 时不存在，Fixed Frame 写它等于整屏空白。
EXPECTED_FIXED_FRAME = "front_mid360"
GUI_CONFIG = PKG_DIR / "config" / "gui.config"
NAV_LAUNCH = PKG_DIR / "launch" / "navigation_sim.launch.py"

# 允许出现在 .rviz 里的话题，逐个注明来源。
ALLOWED_TOPICS = {
    "/robot_description": "robot_state_publisher（simulation.launch.py）",
    "/livox/lidar": "config/bridge.yaml",
    "/livox/lidar_points": "D32 后 LivoxMid360System 插件同帧直发的 PointCloud2",
    "/livox/imu": "config/bridge.yaml",
    "/cloud_registered": "navigation_sim.launch.py 的 LOAM_INTERFACE_PARAMS",
    "/lidar_odometry": "navigation_sim.launch.py 的 LOAM_INTERFACE_PARAMS",
    "/aft_mapped_to_init": "point_lio 里程计",
    "/odometry": "sensor_scan_generation（nav2 odom_topic）",
    "/map": "nav2 map_server（根命名空间，D60）",
    # Nav2 节点被 PushRosNamespace 推进 robot_namespace（D27），话题随之带前缀
    "/diesel/sentry/global_costmap/costmap": "nav2 global_costmap（D27 后带命名空间）",
    "/diesel/sentry/local_costmap/costmap": "nav2 local_costmap（D27 后带命名空间）",
    "/diesel/sentry/local_costmap/published_footprint": "nav2 local_costmap footprint",
    "/plan": "nav2 planner_server（绝对名 remap）",
    "/local_plan": "nav2 controller_server（绝对名 remap）",
    "/initialpose": "RViz SetInitialPose 工具",
    "/goal_pose": "RViz SetGoal 工具",
    "/clicked_point": "RViz PublishPoint 工具",
}

# sim.rviz 是验收最小集（A0/A2 的取证口径），显示项不许被顺手改掉。
# 点云显示项取 `/livox/lidar_points`：D32 之后 `/livox/lidar` 是 CustomMsg，RViz 的
# PointCloud2 插件读不了（c5a7514 起的口径）。
SIM_RVIZ_DISPLAYS = {
    ("rviz_default_plugins/TF", None),
    ("rviz_default_plugins/PointCloud2", "/livox/lidar_points"),
    ("rviz_default_plugins/Map", "/map"),
}

# gz 插件类名白名单：按上游 ign-gui6 / ign-gazebo6 的插件目录核对得出，
# 容器内最终以 `ign gui -l` 的输出为准。
KNOWN_GZ_GUI_PLUGINS = {
    "MinimalScene",
    "GzSceneManager",
    "WorldControl",
    "WorldStats",
    "EntityTree",
    "ComponentInspector",
    "TransformControl",
    "ViewAngle",
    "ImageDisplay",
    "Plotting",
    "TopicViewer",
}

# I12：调车时必须有这几个面板（WorldControl 单步定帧、WorldStats 看 RTF、
# EntityTree + ComponentInspector 查模型与传感器参数）
REQUIRED_GZ_GUI_PLUGINS = {
    "MinimalScene",
    "GzSceneManager",
    "WorldControl",
    "WorldStats",
    "EntityTree",
    "ComponentInspector",
}

# 这几个是浮在 3D 视图上的窗口，必须给出 x/y，否则会正好压在场景中心
POSITIONED_GZ_GUI_PLUGINS = {
    "WorldControl",
    "WorldStats",
    "EntityTree",
    "ComponentInspector",
}

REQUIRED_TUNE_DISPLAYS = {
    ("rviz_default_plugins/RobotModel", "/robot_description"),
    ("rviz_default_plugins/TF", None),
    ("rviz_default_plugins/PointCloud2", "/cloud_registered"),
    ("rviz_default_plugins/Map", "/map"),
    ("rviz_default_plugins/Map", "/diesel/sentry/global_costmap/costmap"),
    ("rviz_default_plugins/Map", "/diesel/sentry/local_costmap/costmap"),
    (
        "rviz_default_plugins/Polygon",
        "/diesel/sentry/local_costmap/published_footprint",
    ),
    ("rviz_default_plugins/Path", "/plan"),
    ("rviz_default_plugins/Path", "/local_plan"),
    ("rviz_default_plugins/Odometry", "/odometry"),
}

REQUIRED_TUNE_TOOLS = {
    "rviz_default_plugins/SetInitialPose",
    "rviz_default_plugins/SetGoal",
    "rviz_default_plugins/PublishPoint",
    "rviz_default_plugins/Measure",
}


class CheckError(AssertionError):
    """断言失败（沿用 assert 的语义，但带可读前缀）。"""


# tune.rviz 里跟着 robot_namespace 走的话题（相对代价地图话题的名字）。
# 它们的全名必须等于 launch 的默认 robot_namespace + 这个名字：写死成根上的
# `/local_costmap/costmap` 时 RViz 订阅一个不存在的绝对名，显示项静默空白。
NAMESPACED_TUNE_TOPICS = {
    ("rviz_default_plugins/Map", "global_costmap/costmap"),
    ("rviz_default_plugins/Map", "local_costmap/costmap"),
    ("rviz_default_plugins/Polygon", "local_costmap/published_footprint"),
}

# 本仓约定（AGENTS.md）：4 空格缩进
_INDENT = "    "


def load_rviz(name):
    path = RVIZ_DIR / name
    if not path.is_file():
        raise CheckError(f"缺少 RViz 配置：{path}")
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def manager(config, name):
    try:
        return config["Visualization Manager"]
    except (KeyError, TypeError):
        raise CheckError(f"{name} 缺少 Visualization Manager 段") from None


def display_pairs(config, name):
    """取 (Class, 话题值) 集合；没有话题的显示项返回 None。

    RobotModel 的话题在 `Description Topic` 下（其余显示项统一是 `Topic`）。
    """
    pairs = set()
    for display in manager(config, name).get("Displays") or []:
        topic = display.get("Topic") or display.get("Description Topic")
        value = topic.get("Value") if isinstance(topic, dict) else None
        pairs.add((display.get("Class"), value))
    return pairs


def check_sim_rviz():
    config = load_rviz("sim.rviz")
    pairs = display_pairs(config, "sim.rviz")
    if pairs != SIM_RVIZ_DISPLAYS:
        raise CheckError(
            "sim.rviz 的显示项被改动了（它是验收最小集，调车视图请放 tune.rviz）："
            f"期望 {sorted(SIM_RVIZ_DISPLAYS)}，实际 {sorted(pairs)}"
        )
    fixed = manager(config, "sim.rviz").get("Global Options", {}).get("Fixed Frame")
    if fixed != EXPECTED_FIXED_FRAME:
        raise CheckError(
            f"sim.rviz 的 Fixed Frame 应为 {EXPECTED_FIXED_FRAME}，实际 {fixed!r}"
            "（纯仿真链没有 map 帧，点云会整屏看不见，D40）"
        )


def check_tune_rviz():
    config = load_rviz("tune.rviz")
    view = manager(config, "tune.rviz")
    fixed = view.get("Global Options", {}).get("Fixed Frame")
    if fixed != EXPECTED_FIXED_FRAME:
        raise CheckError(
            f"tune.rviz 的 Fixed Frame 应为 {EXPECTED_FIXED_FRAME}，实际 {fixed!r}"
            "（纯仿真链没有 map 帧，点云会整屏看不见，D40）"
        )

    pairs = display_pairs(config, "tune.rviz")
    missing = REQUIRED_TUNE_DISPLAYS - pairs
    if missing:
        raise CheckError(f"tune.rviz 缺少必需显示项：{sorted(missing)}")

    unknown = {
        value for _, value in pairs if value is not None and value not in ALLOWED_TOPICS
    }
    if unknown:
        raise CheckError(
            f"tune.rviz 用了白名单外的话题（多半是笔误，RViz 会静默显示空数据）：{sorted(unknown)}；"
            f"确有新话题请把它加进 ALLOWED_TOPICS 并注明来源"
        )

    tools = {tool.get("Class") for tool in view.get("Tools") or []}
    missing_tools = REQUIRED_TUNE_TOOLS - tools
    if missing_tools:
        raise CheckError(f"tune.rviz 缺少工具：{sorted(missing_tools)}")

    saved = (view.get("Views") or {}).get("Saved") or []
    saved_names = {entry.get("Name") for entry in saved if isinstance(entry, dict)}
    if {"TopDownOrtho", "Orbit"} - saved_names:
        raise CheckError(
            f"tune.rviz 需要 TopDownOrtho 与 Orbit 两套视图，实际 {sorted(saved_names)}"
        )


def robot_namespace_defaults():
    """`navigation_sim.launch.py` 里 `robot_namespace` 的默认值。

    只用 ast 读字面量：本文件要在没有 ROS 的宿主上跑（ctest 的常态），
    所以不能 import launch。取不到就返回 None，由调用方决定是否算失败。
    """
    import ast

    tree = ast.parse(NAV_LAUNCH.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = getattr(func, "id", None) or getattr(func, "attr", None)
        if name != "DeclareLaunchArgument":
            continue
        keywords = {keyword.arg: keyword.value for keyword in node.keywords}
        # `DeclareLaunchArgument` 的名字是第一个位置参数（没有 name= 这个关键字）
        argument = node.args[0] if node.args else keywords.get("name")
        if not (
            isinstance(argument, ast.Constant) and argument.value == "robot_namespace"
        ):
            continue
        default = keywords.get("default_value")
        if isinstance(default, ast.Constant):
            return default.value
        return None
    return None


def check_tune_rviz_matches_launch():
    """tune.rviz 里跟着命名空间走的话题，必须与 launch 的默认值一致（D60）。"""
    namespace = robot_namespace_defaults()
    if not namespace:
        raise CheckError(
            f"没能从 {NAV_LAUNCH.name} 读出 robot_namespace 的字符串默认值 —— "
            "本用例靠它拼接 Nav2 话题全名"
        )
    namespace = f"/{namespace.strip('/')}"

    config = load_rviz("tune.rviz")
    pairs = display_pairs(config, "tune.rviz")
    expected = {
        (display_class, f"{namespace}/{topic}")
        for display_class, topic in NAMESPACED_TUNE_TOPICS
    }
    missing = sorted(expected - pairs)
    if missing:
        raise CheckError(
            f"tune.rviz 缺这些带命名空间的话题：{missing}；"
            f"Nav2 节点在 {namespace} 下（D27），话题全名必须是 "
            f"{namespace}/<相对名>，少一层前缀就是订阅一个不存在的绝对名"
        )

    # 反向：白名单里那些相对名的旧写法不许再回到 tune.rviz
    stale = sorted(
        topic
        for _, topic in pairs
        if isinstance(topic, str)
        and not topic.startswith("/")
        and topic in {relative for _, relative in NAMESPACED_TUNE_TOPICS}
    )
    if stale:
        raise CheckError(
            f"tune.rviz 还在用相对话题名 {stale} —— RViz 会把它解析成以 / 开头的"
            "全局名，等于订阅一个不存在的绝对名（D60）"
        )


def check_gui_config():
    if not GUI_CONFIG.is_file():
        raise CheckError(f"缺少 gazebo GUI 配置：{GUI_CONFIG}")
    try:
        root = ET.parse(GUI_CONFIG).getroot()
    except ET.ParseError as exc:
        raise CheckError(f"gui.config 不是合法 XML：{exc}") from None
    if root.tag != "gui":
        raise CheckError(f"gui.config 根节点应为 <gui>，实际 <{root.tag}>")

    plugins = {plugin.get("filename") for plugin in root.iter("plugin")}
    if None in plugins:
        raise CheckError("gui.config 有 <plugin> 缺 filename 属性")
    unknown = plugins - KNOWN_GZ_GUI_PLUGINS
    if unknown:
        raise CheckError(
            f"gui.config 用了白名单外的插件（类名写错时 gz 会静默丢掉面板）：{sorted(unknown)}；"
            f"容器内用 `ign gui -l` 核对后把确认可用的名字加进 KNOWN_GZ_GUI_PLUGINS"
        )
    missing = REQUIRED_GZ_GUI_PLUGINS - plugins
    if missing:
        raise CheckError(f"gui.config 缺少调车面板：{sorted(missing)}")

    for plugin in root.iter("plugin"):
        name = plugin.get("filename")
        keys = {prop.get("key") for prop in plugin.iter("property")}
        if name in POSITIONED_GZ_GUI_PLUGINS and {"x", "y"} - keys:
            raise CheckError(f"gui.config 的 {name} 面板没给 x/y，会压在 3D 视图正中")
        if name == "WorldControl":
            # 写错成 true 的话世界一启动就暂停，所有话题都是空的
            node = plugin.find("start_paused")
            if node is None or (node.text or "").strip() != "false":
                raise CheckError(
                    "gui.config 里 WorldControl 的 start_paused 必须显式写 false"
                )


CHECKS = (
    ("sim.rviz 仍是验收最小集且 Fixed Frame 落在机体系", check_sim_rviz),
    ("tune.rviz 结构、话题白名单与 Fixed Frame", check_tune_rviz),
    ("tune.rviz 话题跟随 launch 的 robot_namespace", check_tune_rviz_matches_launch),
    ("gui.config 结构与插件白名单", check_gui_config),
)


def main():
    failures = 0
    for title, check in CHECKS:
        try:
            check()
        except CheckError as exc:
            failures += 1
            print(f"FAIL {title}: {exc}")
        else:
            print(f"PASS {title}")
    return 1 if failures else 0


def test_all_checks():
    """pytest 入口：与 `main()` 同口径。

    本文件是 argparse 式的独立脚本，`python3 -m pytest` 本来收集不到用例——于是
    「跑一遍 pytest」在用例数为 0 时也算通过，门禁形同虚设。这里显式给一个用例，
    让 ctest 与 pytest 两条路径都能真的失败。
    """
    failures = []
    for title, check in CHECKS:
        try:
            check()
        except CheckError as exc:
            failures.append(f"{title}: {exc}")
    assert not failures, "；".join(failures)


if __name__ == "__main__":
    sys.exit(main())
