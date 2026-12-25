import unittest

import numpy as np

from control_allocation import allocate_scaled_thrust, allocate_thrust
from depth_simulation import depth_example
from thruster_geometry import configuration_matrix


class TestThrustLimits(unittest.TestCase):
    def test_scales_wrench_without_changing_direction(self):
        B = configuration_matrix()
        target = np.array([3, -4, 17, 0.1, -0.5, 0.2])
        nominal = allocate_thrust(B, target)
        lower, upper = np.full(8, -2.0), np.full(8, 3.0)
        forces = allocate_scaled_thrust(B, target, lower, upper)
        self.assertTrue(np.all(forces >= lower - 1e-12))
        self.assertTrue(np.all(forces <= upper + 1e-12))
        self.assertTrue(np.any(np.isclose(forces, lower) | np.isclose(forces, upper)))
        scale = np.linalg.norm(forces) / np.linalg.norm(nominal)
        self.assertLess(scale, 1)
        np.testing.assert_allclose(B @ forces, scale * target, atol=1e-12)

    def test_depth_recovers_at_two_newtons_per_thruster(self):
        _, states, commands, reference = depth_example(thrust_limit=2)
        self.assertGreater(depth_example()[2][0], 8)
        self.assertAlmostEqual(commands[0], 8)
        self.assertLessEqual(np.max(np.abs(commands)), 8 + 1e-12)
        self.assertGreater(np.max(states[:, 2]), reference + 0.05)
        self.assertLess(abs(states[-1, 2] - reference), 0.01)
