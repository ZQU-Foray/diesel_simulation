#!/usr/bin/env python3
"""D60 回归：`/map` 的发布者与它的 lifecycle manager 必须落在同一命名空间。

为什么不写静态断言：这条链坏掉时不报错。M12 把 `map_server` 连同
`namespace=robot_namespace` 一起推进了 `/diesel/sentry`，而 `lifecycle_manager_map`
留在根上，于是 manager 去 configure 一个不存在的 `/map_server`——它管的那台永远停在
`unconfigured`、`/map` 一帧也不发。Gazebo 里场地照常，RViz 的 `Map` 显示项只是空白，
与「话题名写错」「地图文件缺失」几乎无法区分，而「全名对不对」在结构上根本看不出来。

所以这里把 `navigation_sim.launch.py` 真的执行一遍：`generate_launch_description()`
建描述树，再像 launch 一样跑 `OpaqueFunction`（装配函数）拿到全部动作，最后按
「全名 = 命名空间 + 名字」逐层展开（`GroupAction` / `TimerAction` 的成员都算）。
只有两处不真的做：ament 的 share 查询换成桩（宿主没有索引），launch 的日志目录指到
临时目录（默认写 `~/.ros/log`，只读文件系统上会直接抛 `OSError`）。

断言五件事：
  1. 有一个发布 `/map` 的 `map_server`，且它在根命名空间；
  2. `lifecycle_manager_map` 的 `node_names` 逐字命中第 1 条的全名——名字对不上就是
     「configure 一个不存在的节点」，静默失效，正是 2026-11-30 那次「整链收不到地图」；
  3. 那位 manager 与 map_server 在同一个 launcher（`TimerAction`）里，且受 `start_nav2`
     控制——关掉 Nav2 时不该单独留下一个只会刷日志的管理器；
  4. Nav2 组确实推了 `PushRosNamespace`，否则 D27 的参数键重写会失配；
     `navigation_launch.py` 是 stdlib include，本文件不弹开它（那属于 nav2_bringup）；
  5. `robot_namespace` 的默认值与 D27 记的 `/diesel/sentry` 一致（换了就一起改文档）。

用法（两种都行，且都**不需要**先 source）：
    python3 test/test_navigation_sim_launch.py
    python3 -m pytest test/test_navigation_sim_launch.py

pytest 走同目录 `conftest.py` 的重跑钩子备齐 ROS 环境；直接执行时由本文件的
`main()` 自己调用同一个钩子。
"""

from __future__ import annotations

import atexit
import importlib.util
import pathlib
import shutil
import sys
import tempfile

import yaml

PKG_DIR = pathlib.Path(__file__).resolve().parents[1]
PKG_NAME = "diesel_simulation_bringup"
REPO_ROOT = PKG_DIR.parents[1]
LAUNCH = PKG_DIR / "launch" / "navigation_sim.launch.py"

# 按路径加载时给模块起的名字；用一个不会撞上真包名的前缀，免得 stash 掉真模块
_MODULE_NAME = "_nav_sim_launch_under_test"

# 本用例建的临时目录；launch 的运行期一直握着日志目录，所以退出时才清
_SCRATCH = []

# 与 launch 的 `robot_namespace` 默认值同钉一处（D27）
DEFAULT_NAMESPACE = "/diesel/sentry"
MAP_TOPIC = "/map"
MAP_SERVER = "map_server"
MAP_MANAGER = "lifecycle_manager_map"


def _missing_ros_packages_error(exc):
    """环境确实没有 ROS 2 时的说明（conftest 的重跑也救不回来才走到这里）。"""
    return AssertionError(
        "找不到 launch_ros / diesel_sim_tools —— 本用例要真实装配描述树。\n"
        f"conftest.py 已尝试 source /opt/ros/humble/setup.bash 后重跑，仍未成功（缺 {exc.name}）：\n"
        "    source /opt/ros/humble/setup.bash && colcon build --symlink-install"
    )


def _run_launch_module():
    """执行 launch 文件，返回 `(produced, context)`：装配函数产出的动作与 LaunchContext。"""
    try:
        from unittest import mock

        import launch.logging
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, OpaqueFunction
    except ImportError as exc:  # pragma: no cover - 只在裸宿主上走到
        raise _missing_ros_packages_error(exc) from exc

    spec = importlib.util.spec_from_file_location(_MODULE_NAME, LAUNCH)
    if spec is None or spec.loader is None:
        raise AssertionError(f"无法按路径加载 {LAUNCH}")
    module = importlib.util.module_from_spec(spec)

    # 只替换「按包名取 share 目录」这一个函数：它会去找 diesel_localization_bringup
    # 这类本仓之外的包，宿主上没有索引。其余 launch / launch_ros 逻辑原样执行。
    def fake_share(name):
        if name == PKG_NAME:
            return str(PKG_DIR)
        return str(PKG_DIR / "__external__" / name)

    with mock.patch(
        "ament_index_python.packages.get_package_share_directory", fake_share
    ):
        spec.loader.exec_module(module)
        # 执行装配函数时会写 launch 日志：默认落在 ~/.ros/log，只读文件系统上
        # 直接抛 OSError。整个用例跑完才删临时目录（launch 的运行期还捏着它）。
        log_dir = tempfile.mkdtemp(prefix="nav-sim-launch-")
        _SCRATCH.append(log_dir)
        launch.logging.launch_config.reset()
        launch.logging.launch_config.log_dir = log_dir
        description = module.generate_launch_description()
        context = LaunchContext()
        for entity in description.entities:
            if isinstance(entity, DeclareLaunchArgument):
                entity.execute(context)
        assembly = [
            entity
            for entity in description.entities
            if isinstance(entity, OpaqueFunction)
        ]
        if not assembly:
            raise AssertionError(
                "navigation_sim.launch.py 没有 OpaqueFunction 装配函数，"
                "整链的节点不在描述树里"
            )
        produced = []
        for entity in assembly:
            produced.extend(entity.execute(context))
        return produced, context


def _text(value, context):
    """把 substitution / 字符串 / 标量求值成字符串（launch 的 `perform_substitutions`）。"""
    from launch.utilities import (
        normalize_to_list_of_substitutions,
        perform_substitutions,
    )

    if value is None:
        return None
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return str(value)
    if isinstance(value, (list, tuple)):
        parts = [_text(element, context) for element in value]
        return parts[0] if len(parts) == 1 else "".join(parts)
    text = perform_substitutions(context, normalize_to_list_of_substitutions(value))
    # `Parameter` 求值后带着 yaml 文档标记：首行空行 + 末尾 `...` 收尾符
    return text.strip().removesuffix("...").strip()


def _children(entity):
    """按 launch 实际下发顺序展开一个实体的成员。

    `GroupAction.actions` 与 `TimerAction.actions` 都是名字改写后的私有属性，
    公开入口分别只有 `get_sub_entities()`（含 scope 用的 Push/Pop）与
    `_TimerAction__actions`，所以两者都走。
    """
    from launch.actions import GroupAction, TimerAction

    if isinstance(entity, GroupAction):
        return list(entity.get_sub_entities())
    if isinstance(entity, TimerAction):
        return list(entity._TimerAction__actions)
    return []


_CACHE = {}


def _produced():
    """`(produced, context)`，本进程只装配一次（反复执行 launch 会重复写日志）。"""
    if "produced" not in _CACHE:
        _CACHE["produced"] = _run_launch_module()
    return _CACHE["produced"]


def _scoped():
    """`{id(Node): (Node, 生效命名空间)}`：整棵描述树按 launch 的顺序展开。"""
    from launch_ros.actions import Node, PushRosNamespace
    from launch_ros.utilities import make_namespace_absolute, prefix_namespace

    produced, context = _produced()
    found = {}
    base_namespace = context.launch_configurations.get("ros_namespace")

    def walk(entity, namespace):
        if isinstance(entity, PushRosNamespace):
            # PushRosNamespace 收的是一个字符串替换（不是 Parameter），按 ctx 求值
            pushed = _text(entity.namespace, context)
            return make_namespace_absolute(prefix_namespace(namespace, pushed))
        if isinstance(entity, Node):
            found[id(entity)] = (
                entity,
                make_namespace_absolute(prefix_namespace(base_namespace, namespace)),
            )
        scoped = namespace
        for child in _children(entity):
            scoped = walk(child, scoped)
        return namespace

    for entity in produced:
        walk(entity, None)
    return found


def _parameters(node, context):
    """节点参数里 dict 型的那几份，键值都求值成 str / 标量 / list。"""
    raw = node._Node__parameters or ()
    items = raw if isinstance(raw, (list, tuple)) else (raw,)
    merged = {}
    for item in items:
        if not isinstance(item, dict):
            continue  # ParameterFile（nav2_params_sim.yaml）不在这里读
        for key, value in item.items():
            name = key if isinstance(key, str) else _text(key, context)
            if isinstance(value, (bool, int, float)):
                merged[name] = value
            elif isinstance(value, (list, tuple)):
                # 元组内单个列表 = 列表参数（lifecycle 的 `node_names`、costmap 的
                # `plugins`，launch 的 `Parameter` 会逐项包成一份 substitution）
                if len(value) == 1 and isinstance(value[0], (list, tuple)):
                    merged[name] = [_text(each, context) for each in value[0]]
                else:
                    merged[name] = _text(value, context)
            else:
                merged[name] = _text(value, context)
    return merged


def _walk_flat(entities, target=None):
    """展开整棵描述树；给了 `target` 就顺便返回第一个包住它的实体。"""
    out = []
    wrapper = None
    stack = list(entities)
    while stack:
        entity = stack.pop()
        out.append(entity)
        children = _children(entity)
        if (
            target is not None
            and wrapper is None
            and children
            and any(child is target for child in _walk_flat(children))
        ):
            wrapper = entity
        stack.extend(children)
    return (out, wrapper) if target is not None else out


def problems_in():
    """断言整棵描述树，返回问题清单（空表示通过）。"""
    from launch_ros.utilities import make_namespace_absolute

    problems = []
    scoped = _scoped()
    if not scoped:
        return ["描述树里一个 Node 都没有 —— 装配函数没被真的执行"]

    produced, context = _produced()

    executables = {}
    names = {}
    for key, (node, namespace) in scoped.items():
        executables[key] = _text(node._Node__node_executable, context)
        node_name = _text(node._Node__node_name, context)
        names[key] = f"/{(namespace or '').strip('/')}/{node_name}".replace("//", "/")

    servers = [
        key for key, executable in executables.items() if executable == "map_server"
    ]
    if not servers:
        return [
            "描述树里没有 map_server —— 整条链不会发布任何地图，RViz 的 /map 永远空白"
        ]
    if len(servers) > 1:
        problems.append(
            f"描述树里有 {len(servers)} 个 map_server（{sorted(names[k] for k in servers)}），"
            "/map 会有多个发布者（D27 第 3 条）"
        )
    servers = sorted(servers, key=lambda key: names[key])

    server_key = servers[0]
    server, server_namespace = scoped[server_key]
    server_name = names[server_key]
    # `Node(namespace=...)` 是显式的全局命名空间，直接吃掉外层作用域
    # （prefix_namespace：`/diesel/sentry` 推给它，它仍是 `/robot`）。
    # launch_ros 的 `Node` 公开属性拿不到这两项，只能读私有成员。
    explicit_namespace = server._Node__node_namespace
    if explicit_namespace not in (None, ""):
        server_namespace = make_namespace_absolute(_text(explicit_namespace, context))
        node_name = _text(server._Node__node_name, context)
        server_name = f"{server_namespace}/{node_name}"
    topic = _parameter(_parameters(server, context).get("topic_name"))
    if topic != MAP_TOPIC:
        problems.append(
            f"map_server 的 topic_name={topic!r}，RViz 与消费端订的是 {MAP_TOPIC}"
            "（D60：写绝对名，别让读的人靠命名空间去推）"
        )
    if server_namespace:
        problems.append(
            f"/map 的发布者 {server_name} 落在了 {server_namespace} 下 —— 地图是跨机器人"
            "共享资源，必须留在根命名空间（D60 第 1 条）"
        )

    managers = [
        key
        for key, executable in executables.items()
        if executable == "lifecycle_manager" and names[key].endswith(f"/{MAP_MANAGER}")
    ]
    if not managers:
        problems.append(
            f"描述树里没有 /{MAP_MANAGER} —— map_server 不会被 configure，/map 零发布"
        )
        return problems

    manager_key = managers[0]
    manager, manager_namespace = scoped[manager_key]
    managed = _parameters(manager, context).get("node_names")
    if not isinstance(managed, list) or not managed:
        problems.append(f"/{MAP_MANAGER} 没有 node_names，谁都不管")
        return problems

    expected = {name if name.startswith("/") else f"/{name}" for name in managed}
    if server_name not in expected:
        problems.append(
            f"/{MAP_MANAGER} 要管 {sorted(expected)}，而 map_server 的全名是 "
            f"{server_name}（命名空间 {server_namespace or '/'}）—— 名字对不上就等于去"
            "configure 一个不存在的节点：不报错、只刷日志、/map 一帧也不发"
            "（D60 第 2 条）"
        )
    if manager_namespace != server_namespace:
        problems.append(
            f"/{MAP_MANAGER} 在 {manager_namespace or '/'}、map_server 在 "
            f"{server_namespace or '/'}：这一对必须同进同出（D60）"
        )

    _, launcher = _walk_flat(produced, manager)
    if launcher is None:
        problems.append(f"/{MAP_MANAGER} 不在任何 launcher 里，看不出它何时启动")
    else:
        expression = _condition_argument(launcher)
        if expression is None:
            problems.append(
                f"/{MAP_MANAGER} 所在的 {type(launcher).__name__} 没有启动条件 —— "
                "start_nav2:=false 时它照样起，只会刷日志"
            )
        elif expression != "start_nav2":
            problems.append(
                f"/{MAP_MANAGER} 所在的 {type(launcher).__name__} 受 {expression!r} 控制，"
                "不是 start_nav2 —— 关 Nav2 时它不会跟着走"
            )

    wrappers = [
        entity
        for entity in _walk_flat(produced)
        if type(entity).__name__ == "GroupAction"
        and any(
            type(child).__name__ == "PushRosNamespace" for child in _children(entity)
        )
    ]
    if not wrappers:
        problems.append(
            "Nav2 组里没有 PushRosNamespace —— 只传 namespace:= 不会给 Node 加命名空间，"
            "D27 的参数键重写会失配（实测 controller_server 退回默认参数）"
        )
    else:
        for wrapper in wrappers:
            pushed = [
                _text(child.namespace, context)
                for child in _children(wrapper)
                if type(child).__name__ == "PushRosNamespace"
            ]
            if DEFAULT_NAMESPACE not in pushed:
                problems.append(
                    f"Nav2 组推的是 {pushed}，与 D27 记的 {DEFAULT_NAMESPACE} 不一致"
                )

    defaults = _declared_defaults()
    if defaults.get("robot_namespace") != DEFAULT_NAMESPACE:
        problems.append(
            f"robot_namespace 的默认值是 {defaults.get('robot_namespace')!r}，"
            f"本用完按 D27 记的 {DEFAULT_NAMESPACE}；确实要换就一起改文档"
        )

    return problems


def _condition_argument(entity):
    """`IfCondition(<某个 launch 参数>)` 里那个参数的名字。"""
    expression = getattr(entity.condition, "_IfCondition__predicate_expression", None)
    if not isinstance(expression, (list, tuple)) or len(expression) != 1:
        return None
    # `LaunchConfiguration` 把参数名又包成一层 substitution（RHS 为字符串时会出现）
    name = getattr(expression[0], "variable_name", None)
    while isinstance(name, (list, tuple)) and len(name) == 1:
        name = name[0]
    if isinstance(name, (list, tuple)):
        return None
    return getattr(name, "text", name)


def _parameter(value):
    """列表参数降级成单值（`Parameter` 把标量包成一层元组）。"""
    if isinstance(value, list) and len(value) == 1:
        return value[0]
    return value


def _declared_defaults():
    """launch 声明的参数默认值（`DeclareLaunchArgument` 全部执行后的配置表）。"""
    return dict(_produced()[1].launch_configurations)


def main() -> int:
    try:
        problems = problems_in()
        test_costmaps_subscribe_to_shared_map()
        test_web_node_gets_bringup_inputs()
    except AssertionError as exc:
        print(f"FAIL：{exc}")
        return 1
    if problems:
        for problem in problems:
            print(f"FAIL：{problem}")
        return 1
    print(
        f"PASS：/map 由根上的 map_server 发布，{MAP_MANAGER} 按全名 /{MAP_SERVER} "
        f"管理它，Nav2 组仍在 {DEFAULT_NAMESPACE} 下"
    )
    return 0


def test_map_server_and_lifecycle_share_namespace():
    """pytest 入口：整棵描述树必须没有问题。"""
    problems = problems_in()
    assert not problems, "；".join(problems)


def test_costmaps_subscribe_to_shared_map():
    """两个 Nav2 静态层都要订阅根地图，避免相对话题名被机器人命名空间吞掉。"""
    params_path = PKG_DIR / "config" / "nav2_params_sim.yaml"
    params = yaml.safe_load(params_path.read_text(encoding="utf-8"))
    for name in ("local_costmap", "global_costmap"):
        static = params[name][name]["ros__parameters"]["static_layer"]
        assert static.get("map_topic") == MAP_TOPIC, f"{name} 未订阅 {MAP_TOPIC}"


def test_web_node_gets_bringup_inputs():
    """网页包由导航 launch 启动，配置与验收入口来自启动包。"""
    from unittest.mock import patch

    from launch_ros.substitutions import FindPackagePrefix

    _, context = _produced()
    nodes = [
        node
        for node, _ in _scoped().values()
        if _text(node.node_executable, context) == "browser_nav.py"
    ]
    assert len(nodes) == 1
    node = nodes[0]
    assert _text(node.node_package, context) == "diesel_simulation_web"
    assert _condition_argument(node) == "web"
    with patch.object(FindPackagePrefix, "perform", return_value="/sim/install"):
        params = _parameters(node, context)
    assert params["profile_share"] == str(PKG_DIR)
    assert pathlib.Path(params["accept_executable"]) == (
        pathlib.Path("/sim/install") / "lib" / PKG_NAME / "accept.py"
    )
    assert params["allow_control"] == context.launch_configurations["start_nav2"]


def _cleanup() -> None:
    """退出时清掉本用例建的临时目录（launch 的运行期一直握着日志目录）。"""
    for path in _SCRATCH:
        shutil.rmtree(path, ignore_errors=True)


atexit.register(_cleanup)


if __name__ == "__main__":
    # 直接执行时 pytest 不参与，conftest 的重跑钩子要自己叫一次（幂等：
    # 环境已备好时它立即返回 None，不会重复 source 或重复 fork）。
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    import conftest

    _code = conftest.ensure_ros_environment()
    sys.exit(main() if _code is None else _code)
