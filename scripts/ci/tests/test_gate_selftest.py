#!/usr/bin/env python3
"""门禁自检（gate-selftest 作业）的测试外壳。

断言本体是 `scripts/ci/selftest.py`：它把仓库复制到临时目录，注入五类已知缺陷，
断言对应门禁非零退出，最后要求干净副本上三门全绿。这里只把它挂到测试运行器下，
让「注入缺陷确实被拦下」这条结论有可追溯的用例，而不是一行 exit code。
"""

from __future__ import annotations

import pathlib
import subprocess
import sys

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
SELFTEST = REPO_ROOT / "scripts" / "ci" / "selftest.py"


def test_all_injected_defects_are_caught():
    """五条注入必须逐条被拦（缺一条说明门禁被改坏），且干净副本三门全绿。"""
    result = subprocess.run(
        [sys.executable, str(SELFTEST)],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        timeout=600,
        check=False,
    )
    output = result.stdout + result.stderr
    assert result.returncode == 0, output
    caught = [line for line in output.splitlines() if line.startswith("OK 注入")]
    assert len(caught) == 5, output
    assert "门禁自检通过" in output, output
