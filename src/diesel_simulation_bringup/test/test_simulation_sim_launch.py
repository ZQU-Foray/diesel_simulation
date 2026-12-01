#!/usr/bin/env python3
"""D40/D41 回归：机体系 TF 的归属必须只有一个来源。

分工（D41）：几何链 `base_footprint -> chassis -> front_mid360` 由 `robot_state_publisher`
从 SDF 推出（Humble 的 rsp 经 sdformat_urdf 直接吃 SDF，实测会发这两条静态变换）；
`body` 是 SDF 里不存在的帧，由 `simulation.launch.py` 的 `_static_tf` 另发一条。
两边各发一条同名边就是同一个 child 两个父，tf2 单亲规则会把树拆开（D25）。

为什么用静态断言、而不是起仿真断言：这条契约一丢，症状是「只起仿真链时 RViz 什么都
看不见」或「定位一帧也吃不到、状态冻在 `INITIALIZING`」，而 `colcon test` 不该为此
拉起 gazebo。断言只读 launch 的语法结构，能挡住四类回归：

  1. `base_footprint -> body` 消失（point_lio 硬编码的机体帧没有父级，L1 复发）；
  2. launch 自己又发一条 `base_footprint -> front_mid360`（与 rsp 撞车，拆树）；
  3. 定位链也发一份机体系 TF（同一条边多个发布者，D40）；
  4. `robot_state_publisher` 的 SDF 入参被删（几何链整条消失，RViz 与定位全断）。

用法：
    python3 test/test_simulation_sim_launch.py
"""

from __future__ import annotations

import ast
import pathlib
import sys

LAUNCH_DIR = pathlib.Path(__file__).resolve().parents[1] / "launch"
SIM_LAUNCH = LAUNCH_DIR / "simulation.launch.py"
LOC_LAUNCH = LAUNCH_DIR / "localization_sim.launch.py"

TF_EXECUTABLE = "static_transform_publisher"
RSP_EXECUTABLE = "robot_state_publisher"
LIDAR_FRAME = "front_mid360"
BODY_TF_NODE = "body_static_tf"


def _parse(path):
    return ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def _calls(tree, func_name):
    """按出现顺序收集 `func_name(...)` 调用。"""
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == func_name
    ]


def _keyword(call, name):
    for keyword in call.keywords:
        if keyword.arg == name:
            return keyword.value

    return None


def _literal(call, name):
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
    """解析 `--frame-id X --child-frame-id Y`；非字面量保留源码文本供报错指认。"""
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


def _node_names(tree):
    """本文件里所有 static_transform_publisher 节点的名字 → 调用。"""
    found = {}
    for call in _calls(tree, "Node"):
        if _literal(call, "executable") != TF_EXECUTABLE:
            continue
        name = _literal(call, "name") or "<未命名>"
        found.setdefault(name, []).append(call)

    return found


def _static_tf_calls(tree):
    """`_static_tf(name, parent, child, pose)` 的调用。"""
    return _calls(tree, "_static_tf")


def check():
    """返回问题列表；空表示通过。"""
    sim_tree = _parse(SIM_LAUNCH)
    loc_tree = _parse(LOC_LAUNCH)
    problems = []

    helper_calls = {
        (call.args[0].value if call.args else None): call
        for call in _static_tf_calls(sim_tree)
        if call.args and isinstance(call.args[0], ast.Constant)
    }

    # 1) 几何链交给 robot_state_publisher 的 SDF 入参
    rsp_nodes = [
        call
        for call in _calls(sim_tree, "Node")
        if _literal(call, "executable") == RSP_EXECUTABLE
    ]
    if not rsp_nodes:
        problems.append(
            f"simulation.launch.py 没有再起 {RSP_EXECUTABLE}：几何 TF "
            "`base_footprint -> chassis -> front_mid360` 整条消失（D41）"
        )
    else:
        arguments = _keyword(rsp_nodes[0], "arguments")
        rendered = ast.unparse(arguments) if arguments is not None else ""
        if "sdf" not in rendered:
            problems.append(
                f"{RSP_EXECUTABLE} 的 arguments 不再是机器人 SDF（{rendered or '<缺失>'}）："
                "几何链只能从 SDF 推出来（D41）"
            )

    # 2) launch 不得自己再发 `base_footprint -> front_mid360`（会和 rsp 撞车）
    for name, call in helper_calls.items():
        if name == BODY_TF_NODE:
            continue
        if LIDAR_FRAME in ast.unparse(call):
            problems.append(
                f"{name} 又发了一条以 {LIDAR_FRAME} 为子帧的静态 TF：rsp 已经从 SDF 发了"
                " `chassis -> front_mid360`，同 child 两个父会拆树（D25/D41）"
            )

    # 3) body 帧由 launch 发（SDF 里没有这个帧）
    body = helper_calls.get(BODY_TF_NODE)
    if body is None:
        problems.append(
            f"simulation.launch.py 没有发 {BODY_TF_NODE}：point_lio 的 body 帧没有父级，"
            "定位收不到点云（L1）"
        )
    else:
        parent = ast.unparse(body.args[1]) if len(body.args) > 1 else "<缺失>"
        child = ast.unparse(body.args[2]) if len(body.args) > 2 else "<缺失>"
        if "base_frame" not in parent:
            problems.append(
                f"{BODY_TF_NODE} 的父帧是 {parent}，必须取自 robot.base_frame"
            )
        if "body_frame" not in child:
            problems.append(
                f"{BODY_TF_NODE} 的子帧是 {child}，必须取自 robot.body_frame"
            )

    # 4) 定位链不得再发同一对父子（单亲规则）
    for duplicate in (BODY_TF_NODE,):
        if duplicate in _node_names(loc_tree):
            problems.append(
                f"localization_sim.launch.py 又发了一份 {duplicate}："
                "同一个 child 两个父会拆成两棵互不相连的树（tf2 单亲规则，D25/D40）"
            )

    if _static_tf_calls(loc_tree):
        problems.append(
            "localization_sim.launch.py 仍在调用 _static_tf：机体系 TF 统一由 "
            "simulation.launch.py 发布（D40）"
        )

    # 5) 故障注入开关必须保留，否则 L1 无法复现
    if "body_tf" not in SIM_LAUNCH.read_text(encoding="utf-8"):
        problems.append("simulation.launch.py 丢了 body_tf 开关：L1 故障注入无法复现")

    return problems


def main():
    problems = check()

    for problem in problems:
        print(f"FAIL {problem}")

    if problems:
        return 1

    print(
        "PASS 几何链由 robot_state_publisher 从 SDF 推出、launch 只补 body 帧、"
        "定位链不重复发布（D40/D41）"
    )

    return 0


if __name__ == "__main__":
    sys.exit(main())
