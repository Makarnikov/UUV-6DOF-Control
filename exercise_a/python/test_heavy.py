"""Integration checks for the Heavy reference adaptation."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from stabilization_simulation import stabilization_example
from thruster_geometry import heavy_configuration


class TestHeavy(unittest.TestCase):
    def test_geometry_about_cg(self):
        matrix = heavy_configuration()
        self.assertEqual(matrix.shape, (6, 8))
        self.assertEqual(np.linalg.matrix_rank(matrix), 6)
        np.testing.assert_allclose(matrix[5, :4],
                                   np.array([-0.2355, 0.2355, 0.2475, -0.2475]) / np.sqrt(2))
        np.testing.assert_allclose(matrix[:, 4], [0, 0, -1, -0.218, 0.12, 0])
        self.assertEqual(np.linalg.matrix_rank(matrix[:, 1:]), 6)

    def test_gazebo_columns_in_frd(self):
        world = Path(__file__).resolve().parents[2] / "ros2_ws/src/uuv_control/worlds/closed_loop.sdf"
        model = ET.parse(world).find("./world/model[@name='uuv']")
        geometry = model.find("./plugin[@name='ClosedLoopPlant']/geometry")
        motors = np.fromstring(geometry.text, sep=" ").reshape(8, 6)
        positions, directions = np.split(motors, 2, axis=1)
        flu = np.column_stack((directions, np.cross(positions, directions)))
        frd = flu * [1, -1, -1, 1, -1, -1]
        np.testing.assert_allclose(frd.T, heavy_configuration(), atol=1e-12)

    def test_tracking_after_failure(self):
        time, states, forces = stabilization_example(
            planar_reference=(0.08, -0.04), failed_thruster=1, heavy=True)
        self.assertLessEqual(np.max(abs(forces)), 2 + 1e-12)
        self.assertGreater(np.max(abs(forces[time[:-1] < 10, 0])), 0.01)
        self.assertTrue(np.all(forces[time[:-1] >= 10, 0] == 0))
        settled = states[time >= 20]
        self.assertLess(np.max(abs(settled[:, 2] - 2)), 0.06)
        self.assertLess(np.max(abs(np.rad2deg(settled[:, 3:6]) - [0, 0, 45])), 1)
        self.assertLess(np.max(abs(settled[:, 6:8] - [0.08, -0.04])), 0.015)
