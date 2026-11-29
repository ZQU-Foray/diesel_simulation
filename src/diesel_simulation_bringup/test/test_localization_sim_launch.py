#!/usr/bin/env python3
"""L1 回归：point_lio 的 `body` 帧必须有一条父级（`base_footprint → body`）。

D40 之后这条 TF 由 `simulation.launch.py` 统一发布（定位链 include 它就够），
所以本文件只守「定位链不许自己再发一份」这一半；「仿真链必须发这条」由
`test_simulation_sim_launch.py` / ctest `simulation_sim_tf` 守。两半合起来仍能挡住四类回归：

  1. 整条 `base_footprint → body` 静态 TF 消失（L1 原样复发）；
  2. 方向被写成 `body → base_footprint`——tf2 单亲规则会拆树，实测日志
     `Could not find a connection between 'base_footprint' and 'body'`（decision.md D25）；
  3. `body_tf` 开关丢了（L1 的故障注入无法复现，症状与 1 相同）；
  4. 同一条边被两处各发一份（同一个 frame 两个父，同样断树，D40）。

为什么用静态断言、而不是起仿真断言：`colcon test` 不该为此拉起 gazebo。

用法：
    python3 test/test_localization_sim_launch.py
"""

from __future__ import annotations

import ast
import pathlib
import sys

LAUNCH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "launch"
    / "localization_sim.launch.py"
)

BASE_FRAME = "base_footprint"
BODY_FRAME = "body"
TF_EXECUTABLE = "static_transform_publisher"
BODY_TF_SWITCH = "body_tf"


def _calls(tree, func_name):
    """按出现顺序收集 `func_name(...)` 调用。"""
    found = []

    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == func_name
        ):
            found.append(node)

    return found


def _keyword(call, name):
    """取关键字实参的语法节点，没有就 None。"""
    for keyword in call.keywords:
        if keyword.arg == name:
            return keyword.value

    return None


def _literal(call, name):
    """取字符串字面量关键字实参，非字面量返回 None。"""
    node = _keyword(call, name)

    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value

    return None


def _token(element):
    """把参数表里的一项还原成「(字面量值 | None, 源码文本)」。"""
    if isinstance(element, ast.Constant) and isinstance(element.value, str):
        return element.value, repr(element.value)

    return None, ast.unparse(element)


def _frames(call):
    """解析 static_transform_publisher 的 `--frame-id X --child-frame-id Y`。

    参数写成表达式（比如 `LIDAR_POSE[0]`）时字面量是 None，这里只需要判断帧名，
    所以非字面量一律保留源码文本，供报错时指认。
    """
    arguments = _keyword(call, "arguments")

    if not isinstance(arguments, ast.List):
        return None

    tokens = [_token(element) for element in arguments.elts]
    frames = {}
    index = 0

    while index < len(tokens):
        flag = tokens[index][0]

        if flag in ("--frame-id", "--child-frame-id"):
            frames[flag] = (
                tokens[index + 1] if index + 1 < len(tokens) else (None, "<缺失>")
            )
            index += 2
        else:
            index += 1

    return frames


def _declares_argument(tree, name):
    """`DeclareLaunchArgument("<name>")` 出现过（参数本身不启动任何东西）。

    D40 之后定位链不再自己发 `base_footprint → body`，只把故障注入开关透传给
    `simulation.launch.py`；开关一丢，L1 就无法复现，所以仍要断言它还在。
    """
    return any(
        call.args
        and isinstance(call.args[0], ast.Constant)
        and call.args[0].value == name
        for call in _calls(tree, "DeclareLaunchArgument")
    )


def check(launch_path):
    """返回问题列表；空表示通过。"""
    tree = ast.parse(launch_path.read_text(encoding="utf-8"), filename=str(launch_path))
    problems = []

    static_tfs = [
        call
        for call in _calls(tree, "Node")
        if _literal(call, "executable") == TF_EXECUTABLE
    ]

    # 4) 定位链不许自己发机体系 TF（D40）：帧名是唯一可判据，所以只在
    #    `--frame-id` / `--child-frame-id` 上判定。
    for call in static_tfs:
        frames = _frames(call) or {}
        parent = frames.get("--frame-id", (None, "<缺失>"))
        child = frames.get("--child-frame-id", (None, "<缺失>"))
        name = _literal(call, "name") or "<未命名>"

        if parent[0] == BODY_FRAME:
            problems.append(
                f"{name} 把 {BODY_FRAME} 当父帧：同一个 frame 两个父会拆成两棵互不相连的树"
                "（tf2 单亲规则，D25）"
            )
        elif parent[0] == BASE_FRAME and child[0] == BODY_FRAME:
            problems.append(
                f"{name} 又发了一份 {BASE_FRAME} -> {BODY_FRAME}：该条 TF 统一由 "
                "simulation.launch.py 发布（D40），两处各发一份会让 tf2 收到两个父"
            )
        elif child[0] == BODY_FRAME:
            problems.append(
                f"{name} 以 {child[1]} 为子帧：{BODY_FRAME} 只该挂在 {BASE_FRAME} 下（D25）"
            )

    # 3) 故障注入开关必须还在（L1 复现路径）
    if not _declares_argument(tree, BODY_TF_SWITCH):
        problems.append(
            f"launch 里没有声明 {BODY_TF_SWITCH} 参数：L1 的缺帧注入无法复现"
        )

    return problems


def main():
    """跑断言并按仓库习惯报告。"""
    problems = check(LAUNCH)

    for problem in problems:
        print(f"FAIL {problem}")

    if problems:
        return 1

    print(
        f"PASS {LAUNCH.name}：不再重复发 {BASE_FRAME} -> {BODY_FRAME}（由 simulation.launch.py "
        f"统一发布，D40），且保留 {BODY_TF_SWITCH} 故障注入开关"
    )

    return 0


if __name__ == "__main__":
    sys.exit(main())
