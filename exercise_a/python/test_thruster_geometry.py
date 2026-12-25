import unittest

import numpy as np
from numpy.testing import assert_allclose

from thruster_geometry import configuration_matrix, thruster_geometry


class TestThrusters(unittest.TestCase):
    def test_full_rank(self):
        B = configuration_matrix()
        self.assertEqual(B.shape, (6, 8))
        self.assertEqual(np.linalg.matrix_rank(B), 6)
        _, directions = thruster_geometry()
        assert_allclose(np.linalg.norm(directions, axis=1), 1, atol=1e-12, rtol=0)

    def test_vertical_lever_arm(self):
        assert_allclose(configuration_matrix()[:, 4], [0, 0, -1, -0.22, 0.12, 0],
                        atol=1e-12, rtol=0)

    def test_pure_axis_commands(self):
        B = configuration_matrix()
        for axis, forces, magnitude in [
            (0, [1, 1, 1, 1, 0, 0, 0, 0], 2*np.sqrt(2)),
            (2, [0, 0, 0, 0, -1, 1, 1, -1], 4),
            (5, [-1, 1, -1, 1, 0, 0, 0, 0], 4*0.24/np.sqrt(2)),
        ]:
            with self.subTest(axis=axis):
                assert_allclose(B @ forces, np.eye(6)[axis]*magnitude, atol=1e-12, rtol=0)
