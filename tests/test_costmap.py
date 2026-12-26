"""用小型非对称地图检查栅格转换和仿真起点。"""

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/costmap_to_scene.py"


class CostmapTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.source = root / "map.json"
        self.scene = root / "scenes/map.yaml"
        self.config = root / "configs/map.yaml"
        rows = [[100, 100, 0, -1], [100, 100, 0, 100], [0, 0, 0, 100]]
        self.data = {
            "resolution": 0.5,
            "grid_bound": {"x_min": -2, "x_max": 2, "y_min": 3, "y_max": 6},
            "grid_info": [[{"probability": p} for p in row] for row in rows],
            "T_w_body": [{"t": {"a": 0.25, "b": 1.75}, "yaw": -math.pi / 2}],
        }

    def generate(self, height=2.4):
        self.source.write_text(json.dumps(self.data), encoding="utf-8")
        return subprocess.run([sys.executable, SCRIPT, "--input", self.source,
                               "--scene", self.scene, "--config", self.config,
                               "--height", str(height)], capture_output=True, text=True)

    def test_geometry_and_start(self):
        result = self.generate()
        self.assertEqual(result.returncode, 0, result.stderr)
        config = yaml.safe_load(self.config.read_text(encoding="utf-8"))
        self.assertEqual((self.config.parent / config["scene"]).resolve(), self.scene)
        self.assertEqual(config["initial"]["xyz"][:2], [0.25, 1.75])
        self.assertEqual(config["initial"]["rpy_deg"], [0, 0, -90])
        floor, *walls = yaml.safe_load(self.scene.read_text(encoding="utf-8"))["objects"]
        self.assertEqual(floor["xyz"], [0, 2.25, -0.1])
        self.assertEqual(floor["size"], [2, 1.5, 0.2])
        self.assertEqual(floor["color"], [1, 1, 1])
        self.assertEqual(floor["reflectivity"], 0.25)
        self.assertCountEqual([(w["xyz"], w["size"]) for w in walls], [
            ([-0.5, 2, 1.2], [1, 1, 2.4]),
            ([0.75, 2.5, 1.2], [0.5, 1, 2.4]),
        ])

    def test_rejects_bad_map_before_writing(self):
        self.data["T_w_body"][0]["t"]["a"] = -0.25
        self.assertNotEqual(self.generate().returncode, 0)
        self.assertFalse(self.scene.exists())
        self.assertFalse(self.config.exists())

    def test_preserves_existing_config(self):
        self.config.parent.mkdir()
        self.config.write_text("scene: original.yaml\n", encoding="utf-8")
        self.assertNotEqual(self.generate().returncode, 0)
        self.assertEqual(self.config.read_text(encoding="utf-8"), "scene: original.yaml\n")
        self.assertFalse(self.scene.exists())


if __name__ == "__main__":
    unittest.main()
