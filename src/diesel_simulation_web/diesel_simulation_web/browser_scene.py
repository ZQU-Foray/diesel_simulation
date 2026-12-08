"""Project the Gazebo arena in map coordinates and render collision slices."""

import json
import math
import struct
import xml.etree.ElementTree as ET
import zlib
from functools import lru_cache
from pathlib import Path
from threading import Lock
from urllib.parse import parse_qs

from diesel_sim_tools.map_geometry import (
    read_pgm,
    read_pgm_yaml,
    tunnel_open_rectangles,
)

# Five millimeters resolve the metal roof's 20 mm thickness.
HEIGHT_STEP_M = 0.005
BACKGROUND = bytes((37, 44, 49, 255))
CUT_TEXTURE = bytes((173, 184, 186, 255))
PAPER = bytes(4)  # Reveal Gazebo's texture in the top view.
COLLADA = {"": "http://www.collada.org/2005/11/COLLADASchema"}


def _mesh_path(model):
    # RMUL uses the same unscaled mesh in both SDF geometry declarations.
    tree = ET.parse(model)
    visual = tree.findtext(".//visual/geometry/mesh/uri")
    collision = tree.findtext(".//collision/geometry/mesh/uri")
    prefix = f"model://{model.parent.name}/"
    if visual is None or visual != collision or not visual.startswith(prefix):
        raise ValueError(f"{model}: 场地需要同源的 visual 和 collision 网格")
    return model.parent / visual[len(prefix) :]


def _mesh(model):
    path = _mesh_path(model)
    root = ET.parse(path)
    if root.findtext("asset/up_axis", namespaces=COLLADA) != "Z_UP":
        raise ValueError(f"{path}: 场地网格需要 Z_UP")
    mesh = root.find(".//geometry/mesh", COLLADA)
    source_id = mesh.find("vertices/input[@semantic='POSITION']", COLLADA).get(
        "source"
    )[1:]
    positions = mesh.findtext(
        f"source[@id='{source_id}']/float_array", namespaces=COLLADA
    )
    vertices = list(zip(*[iter(map(float, positions.split()))] * 3))

    effects = {
        node.get("id"): node.find(".//diffuse", COLLADA)
        for node in root.findall(".//library_effects/effect", COLLADA)
    }
    materials = {
        node.get("id"): effects[node.find("instance_effect", COLLADA).get("url")[1:]]
        for node in root.findall(".//library_materials/material", COLLADA)
    }
    colors = {}
    for node in root.findall(".//instance_material", COLLADA):
        diffuse = materials[node.get("target")[1:]]
        rgba = diffuse.findtext("color", namespaces=COLLADA)
        colors[node.get("symbol")] = (
            bytes(round(float(value) * 255) for value in rgba.split())
            if rgba
            else PAPER
        )

    triangles = []
    for group in mesh.findall("triangles", COLLADA):
        color = colors[group.get("material")]
        stride = 1 + max(
            int(node.get("offset")) for node in group.findall("input", COLLADA)
        )
        vertex_offset = int(
            group.find("input[@semantic='VERTEX']", COLLADA).get("offset")
        )
        points = group.findtext("p", namespaces=COLLADA).split()[vertex_offset::stride]
        corners = (vertices[int(index)] for index in points)
        triangles.extend((a, b, c, color) for a, b, c in zip(corners, corners, corners))
    atlas = root.findtext(".//library_images/image/init_from", namespaces=COLLADA)
    return triangles, (path.parent / atlas).read_bytes()


def _png(width, height, pixels):
    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data))
        )

    # RGBA, one unfiltered row per scanline, top to bottom.
    stride = 4 * width
    rows = b"".join(
        b"\0" + pixels[i : i + stride] for i in range(0, len(pixels), stride)
    )
    header = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(rows))
        + chunk(b"IEND", b"")
    )


class BrowserScene:
    """Serve optional arena imagery on the official map's XY grid."""

    def __init__(self, official_map, config, frame):
        official_map = Path(official_map)
        grid = read_pgm_yaml(official_map)
        width, height, _, _ = read_pgm(official_map.parent / grid["image"])
        resolution = float(grid["resolution"])
        ox, oy, yaw = json.loads(grid["origin"])
        if yaw != 0:
            raise ValueError("场地显示需要轴对齐的官方栅格")
        parameters = json.loads(Path(config["parameters"]).read_text(encoding="utf-8"))
        triangles, self.texture = _mesh(Path(config["model"]))
        self.triangles = triangles
        self.max_z = round(
            max(point[2] for triangle in triangles for point in triangle[:3]), 6
        )
        self.width, self.height, self.resolution = width, height, resolution
        self.ox, self.oy = ox, oy
        self.metadata = json.dumps(
            {
                "frame": frame,
                "width": width,
                "height": height,
                "resolution": resolution,
                "origin": {"x": ox, "y": oy, "yaw": yaw},
                "field_size": parameters["step_verified"]["inner_field_size"],
                "tunnels": tunnel_open_rectangles(parameters),
                "min_z": 0,
                "max_z": self.max_z,
                "step_z": HEIGHT_STEP_M,
            }
        ).encode()
        self._rays = None
        self._lock = Lock()
        self._image = lru_cache(maxsize=16)(self._render)

    def _trace(self):
        """Intersect the collision mesh with vertical rays at pixel centers."""
        width, height, size = self.width, self.height, self.resolution
        rays = [{} for _ in range(width * height)]
        for a, b, c, color in self.triangles:
            bx, by, bz = (b[i] - a[i] for i in range(3))
            cx, cy, cz = (c[i] - a[i] for i in range(3))
            area = bx * cy - by * cx
            if abs(area) < 1e-12:
                continue  # A vertical face has no projected area.
            x0 = max(0, math.ceil((min(a[0], b[0], c[0]) - self.ox) / size - 0.5))
            x1 = min(
                width - 1, math.floor((max(a[0], b[0], c[0]) - self.ox) / size - 0.5)
            )
            y0 = max(0, math.ceil((min(a[1], b[1], c[1]) - self.oy) / size - 0.5))
            y1 = min(
                height - 1, math.floor((max(a[1], b[1], c[1]) - self.oy) / size - 0.5)
            )
            up = area > 0
            for row in range(y0, y1 + 1):
                y = self.oy + (row + 0.5) * size - a[1]
                start = (height - 1 - row) * width
                for col in range(x0, x1 + 1):
                    x = self.ox + (col + 0.5) * size - a[0]
                    u = (x * cy - y * cx) / area
                    v = (bx * y - by * x) / area
                    if u >= -1e-9 and v >= -1e-9 and u + v <= 1 + 1e-9:
                        # Merge hits on shared triangle edges at the same Z and orientation.
                        z = round(a[2] + u * bz + v * cz, 7)
                        rays[start + col][z, up] = color
        return [sorted(ray.items(), reverse=True) for ray in rays]

    def _render(self, z=None):
        with self._lock:
            if self._rays is None:
                self._rays = self._trace()
        if z is None:
            pixels = b"".join(ray[0][1] if ray else BACKGROUND for ray in self._rays)
        else:
            pixels = b"".join(self._cross_section(ray, z) for ray in self._rays)
        return _png(self.width, self.height, pixels)

    @staticmethod
    def _cross_section(ray, z):
        depth = 0
        color = BACKGROUND
        for (height, up), material in ray:
            if height < z:
                break
            if up and depth == 0:
                color = CUT_TEXTURE if material == PAPER else material
            depth += 1 if up else -1
        return color if depth > 0 else BACKGROUND

    def response(self, path, query):
        """Return a scene asset, or leave unrelated routes to the HTTP server."""
        if path == "/api/scene":
            return 200, "application/json", self.metadata
        if path == "/scene/texture.png":
            return 200, "image/png", self.texture
        if path == "/scene/top.png":
            return 200, "image/png", self._image()
        if path == "/scene/slice.png":
            try:
                values = parse_qs(query, max_num_fields=1)["z"]
                z = float(values[0])
                if not 0 <= z <= self.max_z:
                    raise ValueError
            except (KeyError, ValueError):
                return 400, "application/json", b'{"error":"invalid_height"}'
            z = min(self.max_z, round(round(z / HEIGHT_STEP_M) * HEIGHT_STEP_M, 6))
            return 200, "image/png", self._image(z)
        return None
