"""Read the field grid and derive its tunnel opening rectangles."""


def read_pgm(path):
    """读 P5 二进制 PGM，返回 (width, height, maxval, data)。

    与 `test/test_pcd_align.py` 同一个读取口径：头部四个 token 后即像素区，
    行优先、自上而下（第 0 行是 y 最大处）。
    """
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
    data = bytearray(blob[offset : offset + width * height])
    if len(data) != width * height:
        raise SystemExit(f"{path} 像素段长度不足：{len(data)} != {width * height}")
    return width, height, maxval, data


def read_pgm_yaml(path):
    """读地图 yaml 的关键字段（只取派生图必须与官方完全一致的那几项）。"""
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, sep, value = line.partition(":")
        if sep:
            values[key.strip()] = value.strip()
    return values


def tunnel_open_rect(parameters):
    """隧道开放段投影矩形 (x0, x1, y0, y1)，数值全部来自场地包 parameters.json。"""
    manual = parameters["manual_reference"]
    specified = manual["specified"]
    derived = manual["derived"]
    x0 = specified["highland_southwest"][0] + specified["metal_strip_west_offset"]
    x1 = x0 + specified["metal_strip_width"]
    y0 = derived["highland_north_y"]
    y1 = y0 + specified["tunnel_clear_span"]
    return x0, x1, y0, y1


def tunnel_open_rectangles(parameters):
    """Return the red and blue tunnel openings in the common field frame."""
    x0, x1, y0, y1 = tunnel_open_rect(parameters)
    width, height = parameters["step_verified"]["inner_field_size"]
    return {
        "red": (x0, x1, y0, y1),
        "blue": (width - x1, width - x0, height - y1, height - y0),
    }
