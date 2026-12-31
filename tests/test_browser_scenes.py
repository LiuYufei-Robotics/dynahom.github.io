"""Check browser assets without Isaac Sim, a browser, or a GPU."""

import gzip
import json
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

DEMO = Path(__file__).resolve().parents[1] / "demo"
ASSETS = DEMO / "mj"


def config(name):
    return json.loads((ASSETS / (name + ".json")).read_text())


class BrowserSceneTest(unittest.TestCase):
    def test_mesh_archives_match_scene_references(self):
        for archive, metadata, scenes in [
            ("robot", "control", ("scene", "desktop", "dual")),
            ("franka", "franka", ("franka",)),
        ]:
            files = config(metadata)["files"]
            with gzip.open(ASSETS / (archive + ".bin.gz")) as stream:
                for filename, size in files:
                    self.assertGreater(size, 0)
                    self.assertEqual(len(stream.read(size)), size, filename)
                self.assertFalse(stream.read(1))
            for scene in scenes:
                root = ET.parse(ASSETS / (scene + ".xml"))
                self.assertEqual(
                    {m.get("file") for m in root.findall("asset/mesh")},
                    set(dict(files)),
                )

    def test_reset_and_model_pairings(self):
        nav = (DEMO / "index.html").read_text()
        for mode, policy in [
            ("single", "actor"),
            ("dual", "dual"),
            ("desktop", "actor"),
            ("franka", "franka"),
        ]:
            with self.subTest(mode=mode):
                self.assertIn(f'href="?scene={mode}"', nav)
                with (ASSETS / (policy + ".onnx")).open("rb") as model:
                    self.assertEqual(
                        model.read(1),
                        b"\x08",
                        "Expected an ONNX model with an IR version",
                    )
                xml = "scene" if mode == "single" else mode
                root = ET.parse(ASSETS / (xml + ".xml"))
                self.assertEqual(
                    len(root.findall("actuator/*")), 9 if mode == "franka" else 30
                )
                self.assertIsNotNone(root.find(".//geom[@name='belt']"))
                self.assertIsNotNone(root.find(".//freejoint[@name='freebox']"))
                starts = (
                    config("control")["isaac"]["samples"]["stage4"]
                    if mode == "single"
                    else config("desktop" if mode == "franka" else mode)["starts"]
                )
                expected = dict(single=100, dual=64, desktop=4690, franka=4690)
                self.assertEqual(len(starts), expected[mode])
                self.assertFalse(
                    any(
                        g.get("name", "").startswith(("tray", "rim_"))
                        for g in root.iter("geom")
                    )
                )
                for i, start in enumerate(starts):
                    self.assertEqual(start["id"], i)
                    self.assertAlmostEqual(math.hypot(*start["q"]), 1, places=5)
                    self.assertEqual(len(start["box"]), 3)
                    if mode in ("franka", "desktop"):
                        self.assertAlmostEqual(
                            math.hypot(*start["v"]), start["speed"], places=5
                        )
                    if mode != "franka":
                        self.assertEqual(len(start["joints"]), 30)
                        self.assertEqual(len(start["root"]), 7)
                        self.assertEqual(len(start["goal"]), 3)
                    if mode in ("desktop", "franka"):
                        self.assertTrue(0.35 <= start["speed"] <= 0.7)
                        self.assertEqual(len(start["spin"]), 3)

    def test_shared_tabletop_physics(self):
        roots = [ET.parse(ASSETS / (robot + ".xml")) for robot in ("desktop", "franka")]
        for name in ("conveyor", "parcel"):
            a, b = [root.find(f".//body[@name='{name}']") for root in roots]
            self.assertEqual(ET.tostring(a), ET.tostring(b))
        self.assertEqual(*[r.find("option").get("timestep") for r in roots])
        panda = config("franka")
        self.assertNotIn("starts", panda)
        self.assertNotIn("objects", panda)
        self.assertEqual(panda["slots"], config("desktop")["slots"])
        self.assertEqual(panda["slots"], 3)
        self.assertAlmostEqual(panda["hz"] * panda["substeps"], 240)
        self.assertEqual(
            panda["base"],
            [
                float(x)
                for x in roots[1]
                .find(".//body[@name='panda_link0']")
                .get("pos")
                .split()
            ],
        )

    def test_tabletop_object_library(self):
        scene = config("desktop")
        objects = scene["objects"]
        self.assertEqual(len(objects), 469)
        self.assertEqual(set(objects), {s["asset"] for s in scene["starts"]})
        root = ET.parse(ASSETS / "desktop.xml")
        body = root.find(".//body[@name='parcel']")
        self.assertEqual(body.get("simple"), "false")
        self.assertEqual(len(body.findall("geom")), scene["slots"])
        data = gzip.decompress((ASSETS / "dex3-objects.bin.gz").read_bytes())
        end = 0
        for key, obj in objects.items():
            start, n, count, tex, length = obj["mesh"]
            self.assertEqual(start % 2, 0)
            self.assertGreater(n, 0)
            self.assertGreater(count, 0)
            self.assertEqual(count % 3, 0)
            end = max(end, start + n * 10 + count * 2)
            self.assertLessEqual(end, len(data))
            faces = memoryview(data)[start + n * 10 : start + n * 10 + count * 2].cast(
                "H"
            )
            self.assertLess(max(faces), n)
            if length:
                self.assertEqual(data[tex + 8 : tex + 12], b"WEBP")
                self.assertLessEqual(tex + length, start)
            self.assertTrue(1 <= len(obj["parts"]) <= scene["slots"])
            self.assertEqual(len(obj["samples"]), 10)
            for i in obj["samples"]:
                self.assertEqual(scene["starts"][i]["asset"], key)
        self.assertEqual(end, len(data))
        self.assertEqual(len(scene["groups"]), 8)
        self.assertCountEqual(
            [key for group in scene["groups"].values() for key in group],
            objects.keys(),
        )
