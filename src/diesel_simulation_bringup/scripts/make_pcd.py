#!/usr/bin/env python3
"""从场地包的分件网格派生 3D 先验地图（PCD），供 diesel_localization 消费。

设计约束（与 diesel_localization 的 PCD 加载器一致）：
- 只写 `x y z` 三个 FLOAT32 字段，DATA binary，未压缩
  （见 `diesel_localization_map/src/pcd_loader.cpp` 支持的格式集合）；
- 坐标即 `map` 帧坐标：场地内侧西南角为原点，+x 东、+y 北、z 向上，
  与官方地图 `rmul_2027.yaml` 的 origin `[-0.4, -0.4, 0]` 共用同一坐标系；
- 输出按字典序排序 + 固定头部，保证同样输入得到同样 sha256（manifest 强校验需要）。

输入只读 `models/rmul_2027/meshes/*.dae`（排除 `step_*.dae`：那是官方 STEP 合并网格，
用于外观与碰撞；分件网格与官方地图同源，二者交叉校验见 `test_pcd_align.py`）。

分件 DAE 每个只含一组三角面（顶面 + 侧面 + 底面），顶点按三角形连续排列，因此按
每 3 个顶点取一个三角形，再在三角形内按边长间隔做格点采样，得到可做 GICP 的表面点云。

**可见性裁剪（D61 / issue #17）**：整车只装一台 MID-360（装高 0.28 m，360° 水平扫描），
因此「场内永远看不到的面」进了先验图就只是假解素材——实测 0.3 m 厚围墙的内外两张平行
面会让重定位滑到 0.30 m 的对面并报 `state=OK`。裁剪规则：
- 底面（法线 z < -0.9）直接丢；
- 顶面与朝上的面（法线 z > +0.9）保留；
- 竖直面（|z| < 0.9）按「沿法线外推 PROBE_DISTANCE 后落在官方 PGM 的非占据格上」保留，
  否则视为背面丢弃。用 PGM 判空地而不是按房间矩形判，是为了避开「高地内部顶面在房间内、
  但在侧向扫描里被高地自己挡住」这类特例；
- 朝下的斜不受影响（本仓 27 个分件里 0 个，见 D61 的覆盖面说明）。
"""

import argparse
import hashlib
import math
import pathlib
import struct
import sys
import xml.etree.ElementTree as ET

COLLADA_NS = "{http://www.collada.org/2005/11/COLLADASchema}"
# 采样间隔：8 cm。定位侧 voxel_leaf_m=0.1 / map_voxel_leaf_m=0.25 会再降采样一次，
# 8 cm 已足以保留隧道 0.2495 m 净空与 0.2 m 高地，同时把 PCD 控制在 ~1.2 MB。
DEFAULT_SPACING = 0.08
# 面外推探针长度：0.12 m。这个值取自 issue #17 作者的实测——按「法线方向 0.12 m 外是空地
# 才保留」裁一遍，102433 → 55091 点，同一初值的重定位误差 0.301 m → 0.002 m。
# 0.12 m 足以越过官方 PGM 中分件自身的占据格（围挡 0.3 m 厚、内表面占 1~2 格），
# 又不会跨过相邻分件或打到场地对面的空地。
PROBE_REACH = 0.12
# 探针步长：一行栅格（2.5 cm），与官方地图分辨率一致。
PROBE_STEP = 0.025
# 官方栅格口径，与 `rmul_2027.yaml` 及 diesel_localization 的 grid_from_pgm 一致。
GRID_RESOLUTION = PROBE_STEP
GRID_ORIGIN = (-0.4, -0.4)
# 外场矩形，与 `test_pcd_align.py` 的 OUTER_FIELD 同口径（内场 12×8 + 两侧 0.3 m 围挡）。
OUTER_FIELD = (-0.3, -0.3, 12.3, 8.3)
# 视点铺格：0.5 m 一个候选站点，命中场内空地格才采用。仅 `--strict-visibility` 用。
TARGET_SAMPLE_STEP = 0.5
# 法线 z 分量大于此值判为「朝上的面」，小于相反数判为底面。
FLAT_NORMAL_Z = 0.9
# 保留点的最低高度：6 cm。MID-360 装高 0.28 m、垂直视场 -7°~+52°，室内 0~12 m 范围内
# 低于 6 cm 的表面在实测点云里基本没有回波；地面（0 m）、围挡底面（-0.1 m）与
# floor_wood 从 -0.1 到 0 的斜切带都不进来，2 cm 厚的可通行垫面（ground level 0.002）同理。
VISIBLE_Z_MIN = 0.06
# 场地平面高度：0 m。低于它的点（围挡底面、floor_wood 下沿）一律不采，见 collect。
FIELD_SURFACE_Z = 0.0
# 竖直分层高度：7 cm。装高 0.28 m 的雷达在 0.3 m 厚、0.5 m 高的围挡上能扫到的带约
# 0.1~0.4 m，7 cm 一层在这一带叠出 4~5 层，足以让 GICP 把「墙」当成立体面。
LAYER_HEIGHT = 0.07
# 分层基准：0 m。与高度裁剪阈值解耦，见 footprint_key。
LAYER_ORIGIN = 0.0
PCD_HEADER = """# .PCD v0.7 - Point Cloud Data file format
VERSION 0.7
FIELDS x y z
SIZE 4 4 4
TYPE F F F
COUNT 1 1 1
WIDTH {width}
HEIGHT 1
VIEWPOINT 0 0 0 1 0 0 0
POINTS {points}
DATA binary
"""


def mesh_triangles(dae_path):
    """读出一个 DAE 的三角形列表（顶点每 3 个一组）。"""
    root = ET.parse(dae_path).getroot()
    array = root.find(f".//{COLLADA_NS}float_array[@id='pos-array']")
    if array is None or not array.text:
        raise SystemExit(f"{dae_path} 缺少 pos-array")
    values = [float(token) for token in array.text.split()]
    if len(values) % 9:
        raise SystemExit(f"{dae_path} 的顶点数不是 3 的倍数（每三角形 3 顶点）")
    vertices = [
        (values[i], values[i + 1], values[i + 2]) for i in range(0, len(values), 3)
    ]
    return [tuple(vertices[i : i + 3]) for i in range(0, len(vertices), 3)]


def sample_triangle(triangle, spacing):
    """在三角形内取格点；步长按最长边折算，保证小三角形至少取到 3 个顶点。"""
    a, b, c = triangle
    longest = max(
        sum((p[k] - q[k]) ** 2 for k in range(3)) ** 0.5
        for p, q in ((a, b), (b, c), (c, a))
    )
    steps = max(1, int(longest / spacing + 0.5))
    for i in range(steps + 1):
        for j in range(steps + 1 - i):
            u = i / steps
            v = j / steps
            yield tuple(a[k] + (b[k] - a[k]) * u + (c[k] - a[k]) * v for k in range(3))


def footprint_key(point, voxel):
    """去重用的整数键：水平格 (x, y) + 竖直分层（按 LAYER_ORIGIN 起算）。

    同一列墙面上每隔 spacing 就有一个采样点，只按 x/y 会把整面墙压成一个点；按 z 分层能让
    墙立起来。分层同时保证顶面（z=0.4）与侧面（z 分段）不会互相吃掉对方。

    分层基准 `LAYER_ORIGIN` 与高度裁剪阈值 `VISIBLE_Z_MIN` 是两个独立常量：前者只决定
    纵向分几层，后者只决定哪些高度的点进图。绑在一起会让「调高度阈值」意外改变整张
    先验图的纵向分布。
    """
    col = round(point[0] / voxel)
    row = round(point[1] / voxel)
    layer = round((point[2] - LAYER_ORIGIN) / LAYER_HEIGHT)
    return (col, row, layer)


def triangle_normal(triangle):
    """三角形的单位法线（按顶点顺序的右手法则，Collada 默认逆时针为外法线）。"""
    a, b, c = triangle
    u = [b[k] - a[k] for k in range(3)]
    v = [c[k] - a[k] for k in range(3)]
    normal = (
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    )
    length = sum(component * component for component in normal) ** 0.5
    if length < 1e-9:
        raise SystemExit(f"退化三角形（三点共线）：{triangle}")
    return tuple(component / length for component in normal)


def read_pgm(path):
    """读 P5 二进制 PGM，返回 (width, height, 原始字节)。"""
    blob = path.read_bytes()
    offset = 0
    tokens = []
    while len(tokens) < 4:
        end = blob.index(b"\n", offset)
        tokens.extend(blob[offset:end].split())
        offset = end + 1
    if tokens[0] != b"P5":
        raise SystemExit(f"{path} 不是 P5 PGM")
    width, height = int(tokens[1]), int(tokens[2])
    return width, height, blob[offset : offset + width * height]


def inside_outer_field(x, y):
    """场地坐标是否落在外场矩形内。"""
    x0, y0, x1, y1 = OUTER_FIELD
    return x0 <= x <= x1 and y0 <= y <= y1


class Occupancy:
    """官方 PGM 的占据查询；只用于判断「面外推一步后是不是空地」。"""

    def __init__(self, width, height, data):
        self.width = width
        self.height = height
        # 值与 test_pcd_align.py 同口径：< 65 为占据（255-v 的 0.65 阈值等价）。
        # 展开成 bytearray 而不是 set：射线遍历要按格子反复查，切片下标比哈希快一个量级。
        self.occupied = bytearray(1 if value < 65 else 0 for value in data)

    def is_open(self, x, y):
        """场地坐标 (x, y) 落在栅格外或不占据时返回 True。"""
        return not self._occupied_at(*self._cell(x, y))

    def _cell(self, x, y):
        col = int((x - GRID_ORIGIN[0]) / GRID_RESOLUTION)
        row = int((y - GRID_ORIGIN[1]) / GRID_RESOLUTION)
        return col, row

    def _occupied_at(self, col, row):
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        return bool(self.occupied[(self.height - 1 - row) * self.width + col])


def _centroid(triangle):
    """三角面重心。"""
    count = len(triangle)
    return (
        sum(vertex[0] for vertex in triangle) / count,
        sum(vertex[1] for vertex in triangle) / count,
        sum(vertex[2] for vertex in triangle) / count,
    )


def observation_points(occupancy):
    """在场内自由格里铺一批视点，代表「车能停到哪里」。

    视点必须落在场内空地上：雷达只在场地里、只在空地上工作。
    """
    points = []
    y = OUTER_FIELD[1] + TARGET_SAMPLE_STEP / 2
    while y < OUTER_FIELD[3]:
        x = OUTER_FIELD[0] + TARGET_SAMPLE_STEP / 2
        while x < OUTER_FIELD[2]:
            if occupancy.is_open(x, y) and inside_outer_field(x, y):
                points.append((x, y))
            x += TARGET_SAMPLE_STEP
        y += TARGET_SAMPLE_STEP
    return points


def _segment_blocked(occupancy, start, end, skip):
    """沿 start→end 按栅格步长前进，踩到占据格就判被挡。

    两端各跳过 skip 米：起点是站点（已在空地上），终点是待测点自己所在的面——它本身
    必然落在占据格里，不排掉就永远判成被挡。
    """
    span_x = end[0] - start[0]
    span_y = end[1] - start[1]
    length = math.hypot(span_x, span_y)
    steps = int(length / GRID_RESOLUTION)
    if steps <= 0:
        return False
    margin = int(skip / GRID_RESOLUTION)
    for step in range(margin, steps - margin):
        ratio = (step + 0.5) / steps
        if not occupancy.is_open(start[0] + span_x * ratio, start[1] + span_y * ratio):
            return True
    return False


def surface_visible(triangle, occupancy):
    """面级判据（默认，D61）：这个三角面朝外的方向有没有空地。

    - 底面（法线 −z）：场内雷达从上方看，永远看不到，直接丢。
    - 顶面（法线 +z）：朝上，保留。
    - 竖直面：沿法线外推 PROBE_REACH，第一个非占据格落在场内 → 朝场内可见；落在场外或
      整段都探不到空地 → 这一侧是围挡外表面或被挡住，丢。

    这条判据就是 issue #17 实测有效的那一版：102433 → 55091 点，重定位误差 0.301 → 0.002 m。
    """
    normal = triangle_normal(triangle)
    if normal[2] < -FLAT_NORMAL_Z:
        return False
    if normal[2] > FLAT_NORMAL_Z:
        return True
    centroid_x = sum(vertex[0] for vertex in triangle) / 3
    centroid_y = sum(vertex[1] for vertex in triangle) / 3
    distance = PROBE_STEP
    while distance <= PROBE_REACH + 1e-9:
        probe_x = centroid_x + distance * normal[0]
        probe_y = centroid_y + distance * normal[1]
        if occupancy.is_open(probe_x, probe_y):
            return inside_outer_field(probe_x, probe_y)
        distance += PROBE_STEP
    return False


def point_visible(point, occupancy, viewpoints):
    """逐点射线判据（`--strict-visibility`）：这个采样点能不能被场地里的雷达扫到。

    与 `surface_visible` 的区别在于它连「面朝场内、但采样点落到面外沿」的情况也一起判掉：
    外墙顶面（z = 0.4）的外沿点恰好与外墙面共线，按面判会让外墙外表面的点从顶面上漏进先验图。

    做法是真实的视线检查——只要存在一个站点，它到该点的水平视线不被任何占据格挡住，
    就认为这个点可见。逐点扫全部视点是 O(点数 × 站点数)，纯 Python 下整场约需十几分钟，
    因此不作为默认路径。
    """
    x, y, z = point
    if z < VISIBLE_Z_MIN:
        # 地面层与地面下（floor_wood 底面、围挡底面）都不在雷达视线高度内。
        return False
    if not inside_outer_field(x, y):
        return False
    for viewpoint in viewpoints:
        if _segment_blocked(occupancy, viewpoint, (x, y), PROBE_STEP):
            continue
        return True
    return False


def collect(package_dir, spacing, occupancy, strict=False):
    """合并分件网格可见表面的采样点，按体素去重后返回排序点表。

    默认走面级判据（`surface_visible`）；`strict=True` 额外对每个采样点做射线可见性检查，
    代价是整场十几分钟，只在需要「连外沿点也清掉」时用。
    """
    meshes = sorted((package_dir / "models" / "rmul_2027" / "meshes").glob("*.dae"))
    parts = [path for path in meshes if not path.name.startswith("step_")]
    if not parts:
        raise SystemExit("没有找到分件网格（step_*.dae 以外的 *.dae）")

    viewpoints = observation_points(occupancy) if strict else ()
    voxel = spacing / 2
    unique = {}
    hidden = 0
    for path in parts:
        for triangle in mesh_triangles(path):
            if not surface_visible(triangle, occupancy):
                hidden += 1
                continue
            for point in sample_triangle(triangle, spacing):
                if point[2] < FIELD_SURFACE_Z:
                    # 侧面三角形的下沿落在围挡底面（z = -0.1）。只拦场地平面以下的点，
                    # 不用 VISIBLE_Z_MIN——那是整张图的最低允许高度，标准比这严得多。
                    continue
                if strict and not point_visible(point, occupancy, viewpoints):
                    continue
                unique.setdefault(footprint_key(point, voxel), point)
    points = [unique[key] for key in sorted(unique)]
    return points, [path.name for path in parts], hidden


def write_pcd(points, output):
    """按 x/y/z FLOAT32 binary 写出，返回文件 sha256。"""
    output.parent.mkdir(parents=True, exist_ok=True)
    header = PCD_HEADER.format(width=len(points), points=len(points)).encode("ascii")
    body = bytearray()
    for x, y, z in points:
        body += struct.pack("<fff", x, y, z)
    blob = header + bytes(body)
    output.write_bytes(blob)
    return hashlib.sha256(blob).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--field-package",
        required=True,
        type=pathlib.Path,
        help="diesel_rmul_2027_field 包目录",
    )
    parser.add_argument(
        "--output", required=True, type=pathlib.Path, help="输出 .pcd 路径"
    )
    parser.add_argument(
        "--spacing", type=float, default=DEFAULT_SPACING, help="表面采样间隔（米）"
    )
    parser.add_argument(
        "--grid",
        type=pathlib.Path,
        default=None,
        help="可见性裁剪用的官方 PGM；默认取 <field-package>/maps/rmul_2027/rmul_2027.pgm",
    )
    parser.add_argument(
        "--strict-visibility",
        action="store_true",
        help="逐点射线可见性（更严格，整场十几分钟；默认只做面级判据）",
    )
    args = parser.parse_args()

    package_dir = args.field_package.resolve()
    grid_path = args.grid or package_dir / "maps" / "rmul_2027" / "rmul_2027.pgm"
    if not grid_path.is_file():
        raise SystemExit(f"找不到可见性判据用的官方栅格：{grid_path}")
    occupancy = Occupancy(*read_pgm(grid_path.resolve()))

    points, sources, hidden = collect(
        package_dir, args.spacing, occupancy, strict=args.strict_visibility
    )
    digest = write_pcd(points, args.output.resolve())

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]
    print(
        f"源网格 {len(sources)} 个，剔除不可见三角面 {hidden} 个，"
        f"可见表面采样点 {len(points)}（间隔 {args.spacing} m）"
    )
    print(
        f"范围 x[{min(xs):.3f}, {max(xs):.3f}] y[{min(ys):.3f}, {max(ys):.3f}] z[{min(zs):.3f}, {max(zs):.3f}]"
    )
    print(f"输出 {args.output} sha256={digest}")


if __name__ == "__main__":
    sys.exit(main())
