#!/usr/bin/env python3
"""文档投影检查：`decision.md` 与 `plan.md` 必须如实描述代码当前的样子。

`AGENTS.md` 要求每完成一个逻辑单元同步更新这两份文档，但「写了」和「写对了」是两件事。
这里不比对散文措辞，只核三类能机器判断的事实：

  1. `decision.md` 里新增的决策编号连续、不重号（漏号说明有人合稿合丢了）；
  2. 本次改动引用的编号（`TRACKED_DECISIONS`）在 `decision.md` 里确实成节，且 `plan.md` 也提到；
  3. 文档点名过的交付物路径全部存在（文档没有指向幽灵文件），两份文档的收尾格式合规。

用法（直接跑给当前工作树做体检）：
    python3 test/test_doc_trace.py --decision decision.md --plan plan.md

同一份断言也以 pytest 用例形式暴露给 `colcon test`（见 `test_doc_trace_pytest.py`）。
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys

# 本次改动引入或修改的编号——文档必须跟着它走。
TRACKED_DECISIONS = ("D40", "D41")

# 历史缺口：D33 从未落文（2026-11 合稿时 D32 直接跳到 D34），登记在案而不是
# 让「编号连续」变成永远不可能为真的死条件。新引入的缺口照样拦。
KNOWN_GAPS = frozenset({33})

# 文档点名过的交付物，逐个核对存在性（相对仓库根）。
REFERENCED_PATHS = (
    "src/diesel_simulation_bringup/launch/simulation.launch.py",
    "src/diesel_simulation_bringup/launch/localization_sim.launch.py",
    "src/diesel_simulation_bringup/rviz/sim.rviz",
    "src/diesel_simulation_bringup/rviz/tune.rviz",
    "src/diesel_simulation_bringup/test/test_simulation_sim_launch.py",
    "src/diesel_simulation_bringup/test/test_localization_sim_launch.py",
    "src/diesel_simulation_bringup/test/test_tune_configs.py",
    "src/diesel_simulation_bringup/config/robots/sentry.yaml",
    "src/diesel_simulation_bringup/CMakeLists.txt",
)

HEADING = re.compile(r"^## (D\d+)\b", re.MULTILINE)


def check_decisions(text):
    """编号不得重号，且 D1..Dmax 除 `KNOWN_GAPS` 外必须连续。"""
    problems = []
    numbers = [int(match.group(1)[1:]) for match in HEADING.finditer(text)]

    if not numbers:
        return ["decision.md 里一个 `## D<编号>` 标题都没有"]

    seen = set(numbers)
    duplicates = sorted(number for number in seen if numbers.count(number) > 1)
    if duplicates:
        problems.append(
            f"decision.md 有重号决策：{', '.join(f'D{n}' for n in duplicates)}"
        )

    gaps = [
        n for n in range(1, max(numbers) + 1) if n not in seen and n not in KNOWN_GAPS
    ]
    if gaps:
        problems.append(
            f"decision.md 决策编号不连续，缺 {', '.join(f'D{n}' for n in gaps)}"
            "（多半是合稿时合丢了一节；确属历史缺口就登记进 KNOWN_GAPS）"
        )

    return problems


def check_tracked(decision, plan):
    """本次改动的编号必须在两份文档里都有落点。"""
    problems = []

    for tag in TRACKED_DECISIONS:
        if not re.search(rf"^## {tag}\b", decision, re.MULTILINE):
            problems.append(f"decision.md 缺少 {tag} 决策条目")
        if tag not in plan:
            problems.append(f"plan.md 没有提到 {tag}，进度与决策对不上")

    return problems


def check_paths(root):
    """文档点名过的交付物必须真的存在。"""
    return [
        f"文档引用的路径不存在：{relative}"
        for relative in REFERENCED_PATHS
        if not (root / relative).exists()
    ]


def check_trailing_newline(path, text):
    """AGENTS.md：文件末尾恰好一个空行。"""
    if not text.endswith("\n") or text.endswith("\n\n"):
        return [f"{path.name} 末尾应当恰好一个换行（AGENTS.md 格式约定）"]

    return []


def check(root):
    """在 `root` 下跑全部断言。根目录必须同时含 `decision.md` 与 `plan.md`。"""
    root = pathlib.Path(root)
    decision_path = root / "decision.md"
    plan_path = root / "plan.md"

    missing = [
        str(path.name) for path in (decision_path, plan_path) if not path.is_file()
    ]
    if missing:
        return [f"找不到文档：{', '.join(missing)}"]

    decision = decision_path.read_text(encoding="utf-8")
    plan = plan_path.read_text(encoding="utf-8")

    return (
        check_decisions(decision)
        + check_tracked(decision, plan)
        + check_paths(root)
        + check_trailing_newline(decision_path, decision)
        + check_trailing_newline(plan_path, plan)
    )


def main():
    parser = argparse.ArgumentParser(description="文档投影检查")
    parser.add_argument("--decision", default="decision.md")
    parser.add_argument("--plan", default="plan.md")
    args = parser.parse_args()

    decision_path = pathlib.Path(args.decision)
    plan_path = pathlib.Path(args.plan)
    for path in (decision_path, plan_path):
        if not path.is_file():
            print(f"FAIL 找不到文档：{path}")
            return 1

    decision = decision_path.read_text(encoding="utf-8")
    plan = plan_path.read_text(encoding="utf-8")

    problems = (
        check_decisions(decision)
        + check_tracked(decision, plan)
        # 仓根 = 两份文档所在目录
        + check_paths(decision_path.resolve().parent)
        + check_trailing_newline(decision_path, decision)
        + check_trailing_newline(plan_path, plan)
    )

    for problem in problems:
        print(f"FAIL {problem}")

    if problems:
        return 1

    print(
        f"PASS {decision_path.name} 决策编号连续、{', '.join(TRACKED_DECISIONS)} 已落点；"
        f"{plan_path.name} 同步；{len(REFERENCED_PATHS)} 个引用路径均存在"
    )

    return 0


if __name__ == "__main__":
    sys.exit(main())
