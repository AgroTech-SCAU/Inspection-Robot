"""Smoke tests for the MuJoCo scene and ROS bridge prerequisites."""

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "src" / "inspection_robot_sim" / "scripts"
sys.path.insert(0, str(SCRIPTS))

import mujoco  # noqa: E402
from scene_loader import scene_xml  # noqa: E402


class SceneTest(unittest.TestCase):
    def test_scene_loads_with_sensors_and_cameras(self):
        model = mujoco.MjModel.from_xml_string(scene_xml())
        self.assertEqual(model.nu, 8)
        self.assertEqual(model.ncam, 2)
        self.assertGreaterEqual(model.nsensor, 8)

    def test_scene_steps_forward(self):
        model = mujoco.MjModel.from_xml_string(scene_xml())
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        mujoco.mj_step(model, data, nstep=10)
        self.assertGreater(data.time, 0.0)
        self.assertFalse(any(math.isnan(value) for value in data.qpos))


if __name__ == "__main__":
    unittest.main()
