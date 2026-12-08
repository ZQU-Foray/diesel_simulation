"""Verify the browser projection against the arena's collision geometry."""

import json
import struct
import sys
import unittest
import zlib
from pathlib import Path

BRINGUP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BRINGUP.parent / "diesel_simulation_web"))
sys.path.insert(0, str(BRINGUP.parent / "diesel_sim_tools"))

from diesel_sim_tools.map_geometry import read_pgm
from diesel_simulation_web.browser_scene import BACKGROUND, BrowserScene


class BrowserSceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        field = BRINGUP.parent / "diesel_rmul_2027_field"
        maps = field / "maps/rmul_2027"
        cls.model = field / "models/rmul_2027"
        cls.official = maps / "rmul_2027.pgm"
        cls.scene = BrowserScene(
            maps / "rmul_2027.yaml",
            {"model": cls.model / "model.sdf", "parameters": maps / "parameters.json"},
            "map",
        )

    def pixels(self, path, query=""):
        status, content_type, png = self.scene.response(path, query)
        self.assertEqual((status, content_type), (200, "image/png"))
        self.assertEqual(struct.unpack_from(">II", png, 16), (512, 352))
        idat_length = struct.unpack_from(">I", png, 33)[0]
        raw = zlib.decompress(png[41 : 41 + idat_length])
        self.assertEqual(len(raw), 352 * (1 + 4 * 512))
        return raw

    def pixel(self, pixels, x, y):
        col = int((x - self.scene.ox) / self.scene.resolution)
        row = self.scene.height - 1 - int((y - self.scene.oy) / self.scene.resolution)
        index = row * (4 * self.scene.width + 1) + 1 + 4 * col
        return pixels[index : index + 4]

    def test_color_assets_use_gazebo_materials(self):
        _, _, metadata = self.scene.response("/api/scene", "")
        spec = json.loads(metadata)
        self.assertEqual(spec["frame"], "map")
        self.assertEqual(spec["origin"], {"x": -0.4, "y": -0.4, "yaw": 0})
        self.assertEqual(spec["field_size"], [12, 8])
        self.assertEqual(spec["max_z"], 0.42)
        _, _, texture = self.scene.response("/scene/texture.png", "")
        self.assertEqual(
            texture, (self.model / "materials/textures/official_top.png").read_bytes()
        )
        top = self.pixels("/scene/top.png")
        self.assertEqual(self.pixel(top, 3.5, 7.46), bytes(4))
        self.assertEqual(self.pixel(top, 8.5, 0.54), bytes(4))
        self.assertEqual(self.pixel(top, 6, 4), bytes((0, 255, 0, 255)))

    def test_both_tunnels_have_the_same_opening_roof_and_support(self):
        # Probe the open span below, inside, and above the mesh's 250–270 mm roof,
        # then its solid support beyond the span.
        for z, roof, support in (
            (0.15, False, True),
            (0.26, True, True),
            (0.28, False, False),
        ):
            with self.subTest(z=z):
                pixels = self.pixels("/scene/slice.png", f"z={z}")
                for x, y, solid in (
                    (3.5, 7.46, roof),
                    (8.5, 0.54, roof),
                    (3.5, 7.91, support),
                    (8.5, 0.09, support),
                ):
                    self.assertEqual(self.pixel(pixels, x, y) != BACKGROUND, solid)

    def test_invalid_heights_are_rejected(self):
        for query in ("", "z=NaN", "z=inf", "z=-1", "z=0.425", "z=0.15&z=0.26"):
            with self.subTest(query=query):
                self.assertEqual(self.scene.response("/scene/slice.png", query)[0], 400)

    def test_cleared_navigation_pixels_have_no_chassis_height_collision(self):
        width, _, _, official = read_pgm(self.official)
        _, _, _, navigation = read_pgm(BRINGUP / "map/nav2/rmul_2027_nav.pgm")
        # The simulation chassis box is 0.15 m tall.
        pixels = self.pixels("/scene/slice.png", "z=0.15")
        changed = [
            i for i, (old, new) in enumerate(zip(official, navigation)) if old != new
        ]
        self.assertTrue(changed)
        for index in changed:
            row, col = divmod(index, width)
            offset = row * (1 + 4 * width) + 1 + 4 * col
            self.assertEqual(pixels[offset : offset + 4], BACKGROUND, (row, col))


if __name__ == "__main__":
    unittest.main()
