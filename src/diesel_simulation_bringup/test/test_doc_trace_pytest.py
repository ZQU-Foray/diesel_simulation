#!/usr/bin/env python3
"""`decision.md` / `plan.md` 的投影门禁（pytest 形态）。

断言本体在 `test_doc_trace.py`（同一份 `check()`，命令行也能单独跑）；这里只负责把
它挂到 `colcon test` / pytest 下，并提供两个反例——没有反例的门禁等于没写。
"""

from __future__ import annotations

import importlib.util
import pathlib

import pytest

HERE = pathlib.Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]  # src/diesel_simulation_bringup/test -> 仓根

_spec = importlib.util.spec_from_file_location("_doc_trace", HERE / "test_doc_trace.py")
doc_trace = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(doc_trace)


def _write(root, decision, plan):
    (root / "decision.md").write_text(decision, encoding="utf-8")
    (root / "plan.md").write_text(plan, encoding="utf-8")
    return root


def test_repository_docs_match_code(tmp_path):
    """本仓的两份文档不得指向幽灵文件、不得缺号或漏写本轮决策。"""
    problems = doc_trace.check(REPO_ROOT)
    assert problems == [], "\n".join(problems)


def test_missing_tracked_decision_is_reported(tmp_path):
    """反例：plan.md 提到 D40 但 decision.md 没这一节时，门禁必须报出来。"""
    root = _write(
        tmp_path,
        "## D1 甲\n\n正文\n",
        "## 计划\n\n对齐 D40。\n",
    )
    problems = doc_trace.check(root)
    assert any("缺少 D40" in problem for problem in problems), problems


def test_duplicate_decision_number_is_reported(tmp_path):
    """反例：同一个编号出现两次（合稿时的典型事故）必须被拦住。"""
    root = _write(
        tmp_path,
        "## D1 甲\n\n正文\n\n## D1 乙\n\n正文\n\n## D40 丙\n\n正文\n",
        "## 计划\n\n对齐 D40。\n",
    )
    problems = doc_trace.check(root)
    assert any("重号" in problem for problem in problems), problems


@pytest.mark.parametrize("text", ["正文", "正文\n\n"])
def test_trailing_newline_contract(tmp_path, text):
    """反例：末尾无换行、或末尾多一个空行，都不合 AGENTS.md 的格式约定。"""
    problems = doc_trace.check_trailing_newline(pathlib.Path("plan.md"), text)
    assert problems, text
