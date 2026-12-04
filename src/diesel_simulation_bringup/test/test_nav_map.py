#!/usr/bin/env python3
"""A3 的前置回归：派生的导航栅格必须「只开了隧道，没动别处」。

三条断言（口径写进 `decision.md` D16，勿改而不留痕）：

1. 差异有界：只有开放段内的顶板投影及相邻的占据边缘变成自由，实际变化红方 481 / 蓝方 512 格。
2. 通道够宽：红方 x = 2.6..4.3 的每一列及其蓝方对称列
   在 y 方向存在 ≥ 0.70 m 的连续自由带
   （实测 0.75 m）。0.70 是下限：底盘宽 0.24 m + 两侧各留 0.2 m 安全余量 ≈ 0.64，再留一格
   抖动余量。
3. 规格应匹配红方 x 3.325..3.675 / y 7.06..7.86 和蓝方的中心对称位置。

用法：
    python3 test/test_nav_map.py [--official-pgm ...] [--nav-pgm ...]
"""

import argparse
import json
import pathlib
import sys

RESOLUTION = 0.025
ORIGIN = (-0.4, -0.4)
# 隧道开放段：x 由「高地西南角 x + 金属顶西偏 = 2.5 + 0.825」起、宽 metal_strip_width=0.35；
# y 由 highland_north_y=7.06 起、长 tunnel_clear_span=0.8。与
# parameters.json 的 step_verified/red_roof_xy_bounds 的 x 分量一致。
EXPECTED_RECT = (3.325, 3.675, 7.06, 7.86)
EXPECTED_BLUE = (8.325, 8.675, 0.14, 0.94)
FIELD_SIZE = (12.0, 8.0)
# 走廊宽度下限：底盘 0.24 m + 0.2 m 安全余量 × 2 ≈ 0.64，取 0.70 留一格抖动。
MIN_CORRIDOR_WIDTH = 0.70
# 连续覆盖进出口外侧，逐列检查顶板边缘的单格障碍。
RED_PROBE_RANGE = (2.6, 4.3)
YAML_MUST_MATCH = (
    "mode",
    "resolution",
    "origin",
    "negate",
    "occupied_thresh",
    "free_thresh",
)

TEST_DIR = pathlib.Path(__file__).resolve().parent
BRINGUP = TEST_DIR.parent
FIELD = BRINGUP.parent / "diesel_rmul_2027_field"


def read_pgm(path):
    """读 P5 二进制 PGM，返回 (width, height, maxval, data)。"""
    blob = path.read_bytes()
    offset = 0
    tokens = []
    while len(tokens) < 4:
        end = blob.index(b"\n", offset)
        tokens.extend(blob[offset:end].split())
        offset = end + 1
    if tokens[0] != b"P5":
        raise SystemExit(f"{path} 不是 P5 PGM")
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    data = blob[offset : offset + width * height]
    if len(data) != width * height:
        raise SystemExit(f"{path} 像素段长度不足：{len(data)} != {width * height}")
    return width, height, maxval, data


def read_yaml(path):
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, sep, value = line.partition(":")
        if sep:
            values[key.strip()] = value.strip()
    return values


def tunnel_open_rect(parameters):
    """与 make_nav_map.py 同一条推导式（两边都必须由 parameters.json 决定）。"""
    manual = parameters["manual_reference"]
    specified = manual["specified"]
    derived = manual["derived"]
    x0 = specified["highland_southwest"][0] + specified["metal_strip_west_offset"]
    x1 = x0 + specified["metal_strip_width"]
    y0 = derived["highland_north_y"]
    y1 = y0 + specified["tunnel_clear_span"]
    return x0, x1, y0, y1


def rect_cells(width, height, rect):
    """根据官方 PGM 的中心坐标与横向一列边缘，计算允许校正的像元。"""
    x0, x1, y0, y1 = rect
    cols = [
        col
        for col in range(width)
        if x0 - RESOLUTION <= ORIGIN[0] + (col + 0.5) * RESOLUTION < x1 + RESOLUTION
    ]
    rows = [
        row
        for row in range(height)
        if y0 <= ORIGIN[1] + (height - row - 0.5) * RESOLUTION < y1
    ]
    return {(col, row) for col in cols for row in rows}


def is_occupied(value):
    """与 test_pcd_align.py 同一阈值：值 < 65 视为占据（255-v 的 0.65 占据阈等价）。"""
    return value < 65


def free_run_at_column(data, width, height, col, target_y):
    """某列上包含 target_y 的连续自由带长度（米）：从 target_y 所在格向上下扩展到障碍为止。"""
    row = int((target_y - ORIGIN[1]) / RESOLUTION)
    row = min(max(row, 0), height - 1)
    # PGM 自上而下存储：索引行 = height-1-row
    index_row = height - 1 - row
    if is_occupied(data[index_row * width + col]):
        return 0.0
    top = index_row
    while top - 1 >= 0 and not is_occupied(data[(top - 1) * width + col]):
        top -= 1
    bottom = index_row
    while bottom + 1 < height and not is_occupied(data[(bottom + 1) * width + col]):
        bottom += 1
    return (bottom - top + 1) * RESOLUTION


def check_rect_source(parameters):
    rect = tunnel_open_rect(parameters)
    problems = [
        f"矩形第 {index} 项：parameters.json 推出 {got:.4f}，工程口径 {want:.4f}"
        for index, (got, want) in enumerate(zip(rect, EXPECTED_RECT))
        if abs(got - want) > 1e-6
    ]
    if problems:
        raise SystemExit(
            "FAIL: 隧道开放段矩形与 parameters.json 不一致\n" + "\n".join(problems)
        )
    print(f"矩形来源 OK: x {rect[0]:.3f}..{rect[1]:.3f} y {rect[2]:.3f}..{rect[3]:.3f}")


def check_diff(official, nav):
    off_w, off_h, off_max, off_data = official
    nav_w, nav_h, nav_max, nav_data = nav
    if (off_w, off_h, off_max) != (nav_w, nav_h, nav_max):
        raise SystemExit(
            f"FAIL: 尺寸/量程不同 official=({off_w},{off_h},{off_max}) nav=({nav_w},{nav_h},{nav_max})"
        )
    red = rect_cells(nav_w, nav_h, EXPECTED_RECT)
    blue = {(nav_w - 1 - col, nav_h - 1 - row) for col, row in red}
    if len(red) != 512 or red & blue:
        raise SystemExit("FAIL: 两处开放段栅格规格无效")
    red_indices = {row * nav_w + col for col, row in red}
    blue_indices = {row * nav_w + col for col, row in blue}
    expected = {i for i in red_indices | blue_indices if is_occupied(off_data[i])}
    changed = {i for i, (old, new) in enumerate(zip(off_data, nav_data)) if old != new}
    if (len(changed & red_indices), len(changed & blue_indices)) != (481, 512):
        raise SystemExit("FAIL: 红蓝两侧变化格数与已核对的官方图不一致")
    if changed != expected or any(nav_data[i] != nav_max for i in expected):
        raise SystemExit(
            f"FAIL: 两侧差异越界（多 {len(changed - expected)} 格，少 {len(expected - changed)} 格）"
        )
    print("差异有界 OK: 红方清空 481 格，蓝方清空 512 格，支承和其余像元一致")


def check_corridor_width(nav):
    width, height, _maxval, data = nav
    target_y = (EXPECTED_RECT[2] + EXPECTED_RECT[3]) / 2
    narrow = []
    x0, x1 = RED_PROBE_RANGE
    start, end = [int((x - ORIGIN[0]) / RESOLUTION) for x in (x0, x1)]
    red = range(start, end + 1)
    for side, cols, y in (
        ("红方", red, target_y),
        ("蓝方", [width - 1 - col for col in red], FIELD_SIZE[1] - target_y),
    ):
        for col in cols:
            run = free_run_at_column(data, width, height, col, y)
            if run < MIN_CORRIDOR_WIDTH:
                x = ORIGIN[0] + (col + 0.5) * RESOLUTION
                narrow.append(
                    f"{side} x={x:.4f} 自由带 {run:.3f} m < {MIN_CORRIDOR_WIDTH} m"
                )
    if narrow:
        raise SystemExit("FAIL: 隧道走廊过窄\n" + "\n".join(narrow))
    print(f"走廊宽度 OK: 各列自由带 ≥ {MIN_CORRIDOR_WIDTH:.2f} m")


def check_yaml(official_yaml, nav_yaml):
    for key in YAML_MUST_MATCH:
        if official_yaml.get(key) != nav_yaml.get(key):
            raise SystemExit(
                f"FAIL: yaml 字段 {key} 与官方不一致："
                f"{nav_yaml.get(key)!r} != {official_yaml.get(key)!r}"
            )
    print(f"yaml 一致 OK: {', '.join(YAML_MUST_MATCH)}")


def main():
    parser = argparse.ArgumentParser(description="派生导航栅格的有界性回归")
    parser.add_argument(
        "--official-pgm",
        type=pathlib.Path,
        default=FIELD / "maps/rmul_2027/rmul_2027.pgm",
    )
    parser.add_argument(
        "--official-yaml",
        type=pathlib.Path,
        default=FIELD / "maps/rmul_2027/rmul_2027.yaml",
    )
    parser.add_argument(
        "--parameters",
        type=pathlib.Path,
        default=FIELD / "maps/rmul_2027/parameters.json",
    )
    parser.add_argument(
        "--nav-pgm", type=pathlib.Path, default=BRINGUP / "map/nav2/rmul_2027_nav.pgm"
    )
    parser.add_argument(
        "--nav-yaml",
        type=pathlib.Path,
        default=BRINGUP / "map/nav2/rmul_2027_nav.yaml",
    )
    args = parser.parse_args()

    parameters = json.loads(args.parameters.read_text(encoding="utf-8"))
    official = read_pgm(args.official_pgm)
    nav = read_pgm(args.nav_pgm)

    check_rect_source(parameters)
    x0, x1, y0, y1 = tunnel_open_rect(parameters)
    span_x, span_y = parameters["step_verified"]["inner_field_size"]
    blue = (span_x - x1, span_x - x0, span_y - y1, span_y - y0)
    if any(
        abs(actual - expected) > 1e-6 for actual, expected in zip(blue, EXPECTED_BLUE)
    ):
        raise SystemExit(f"FAIL: 蓝方开放段与规格不一致：{blue!r}")
    check_yaml(read_yaml(args.official_yaml), read_yaml(args.nav_yaml))
    check_diff(official, nav)
    check_corridor_width(nav)
    print("PASS: 派生导航栅格只打开了隧道开放段，走廊宽度满足 A3 规划需要")
    return 0


if __name__ == "__main__":
    sys.exit(main())
