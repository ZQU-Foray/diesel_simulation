"""A/B 零噪声入口契约：默认带噪，显式开关经三层 launch 到达 SDF。

只解析 launch 源码，不启动 Gazebo；在线同轨迹实验及 A2/A12 验收另行执行。
"""

import ast
import itertools
from pathlib import Path

import pytest

LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"
ARG = "experiment_zero_noise"
LAYERS = (
    "navigation_sim.launch.py",
    "localization_sim.launch.py",
    "simulation.launch.py",
)


def _calls(tree, name):
    return (
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == name
    )


def _keyword(call, key):
    return next((kw.value for kw in call.keywords if kw.arg == key), None)


def _argument(call):
    if call.args and isinstance(call.args[0], ast.Constant):
        return call.args[0].value
    return None


def _is_configuration(node):
    return (
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "LaunchConfiguration"
        and _argument(node) == ARG
    )


def _included_arguments(tree, target):
    """仅检查指定 include 的 launch_arguments，拒绝旁路节点的同名键。"""
    includes = [
        node
        for node in _calls(tree, "IncludeLaunchDescription")
        if target in ast.unparse(node.args[0])
    ]
    assert len(includes) == 1, f"{target}: expected exactly one include"
    arguments = _keyword(includes[0], "launch_arguments")
    assert (
        isinstance(arguments, ast.Call)
        and isinstance(arguments.func, ast.Attribute)
        and arguments.func.attr == "items"
        and isinstance(arguments.func.value, ast.Dict)
    ), f"{target}: launch_arguments must use dictionary .items()"
    return dict(zip(arguments.func.value.keys, arguments.func.value.values))


def _sources():
    return {name: (LAUNCH_DIR / name).read_text(encoding="utf-8") for name in LAYERS}


def _check_contract(sources):
    trees = {name: ast.parse(sources[name], filename=name) for name in LAYERS}
    for name, tree in trees.items():
        declarations = [
            node
            for node in _calls(tree, "DeclareLaunchArgument")
            if _argument(node) == ARG
        ]
        assert len(declarations) == 1, f"{name}: declare {ARG} exactly once"
        default = _keyword(declarations[0], "default_value")
        assert (
            isinstance(default, ast.Constant) and default.value == "false"
        ), f"{name}: omitted flag must use the noisy SDF"

    for upstream, downstream in itertools.pairwise(LAYERS):
        args = _included_arguments(trees[upstream], downstream)
        forwarding = [
            value
            for key, value in args.items()
            if isinstance(key, ast.Constant) and key.value == ARG
        ]
        assert len(forwarding) == 1 and _is_configuration(
            forwarding[0]
        ), f"{upstream} -> {downstream}: forward the actual launch flag, not a constant"

    simulation = trees[LAYERS[-1]]
    # Behavior guard: only the explicit true branch selects zero_noise_sdf; otherwise
    # the original robot.sdf is passed into the spawn path unchanged.
    selections = [
        node
        for node in ast.walk(simulation)
        if isinstance(node, ast.Assign)
        and any(
            isinstance(target, ast.Name) and target.id == "robot_sdf"
            for target in node.targets
        )
    ]
    assert len(selections) == 1 and isinstance(selections[0].value, ast.IfExp)
    selection = selections[0].value
    assert isinstance(selection.test, ast.Name) and selection.test.id == "zero_noise"
    assert ast.unparse(selection.body) == "zero_noise_sdf(robot.sdf)"
    assert ast.unparse(selection.orelse) == "robot.sdf"
    # Choosing a local variable without passing it to spawn_entity would be a silent no-op.
    assert any(
        isinstance(node, ast.Call)
        and any(
            isinstance(arg, ast.Name) and arg.id == "robot_sdf" for arg in node.args
        )
        for node in ast.walk(simulation)
    )
    decisions = [
        node
        for node in ast.walk(simulation)
        if isinstance(node, ast.Assign)
        and any(
            isinstance(target, ast.Name) and target.id == "zero_noise"
            for target in node.targets
        )
    ]
    assert len(decisions) == 1
    expected = ast.parse(
        "LaunchConfiguration('experiment_zero_noise').perform(context) == 'true'",
        mode="eval",
    ).body
    assert ast.dump(decisions[0].value) == ast.dump(expected)


def test_default_noisy_and_true_forwarded_to_simulation():
    _check_contract(_sources())


@pytest.mark.parametrize("upstream,downstream", list(itertools.pairwise(LAYERS)))
def test_missing_link_is_detected(upstream, downstream):
    sources = _sources()
    before = sources[upstream]
    sources[upstream] = before.replace(
        '"experiment_zero_noise": LaunchConfiguration("experiment_zero_noise"),',
        '"experiment_zero_noise": "false",',
        1,
    )
    assert sources[upstream] != before, "mutation must exercise a real launch link"
    with pytest.raises(AssertionError, match=f"{upstream} -> {downstream}"):
        _check_contract(sources)


def test_default_changed_is_detected():
    sources = _sources()
    before = sources[LAYERS[0]]
    sources[LAYERS[0]] = before.replace(
        '"experiment_zero_noise",\n                default_value="false",',
        '"experiment_zero_noise",\n                default_value="true",',
        1,
    )
    assert sources[LAYERS[0]] != before, "mutation must exercise the entry default"
    with pytest.raises(AssertionError, match="noisy SDF"):
        _check_contract(sources)
