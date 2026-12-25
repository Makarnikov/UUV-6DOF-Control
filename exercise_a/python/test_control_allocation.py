import unittest

import numpy as np
from numpy.testing import assert_allclose

from control_allocation import allocate_thrust
from thruster_geometry import configuration_matrix


class TestAllocation(unittest.TestCase):
    def test_surge(self):
        B = configuration_matrix()
        target = [20, 0, 0, 0, 0, 0]
        forces = allocate_thrust(B, target)
        expected = [5*np.sqrt(2)]*4 + [0]*4
        assert_allclose(forces, expected, atol=1e-10, rtol=0)
        assert_allclose(B @ forces, target, atol=1e-10, rtol=0)

    def test_mixed_wrench_minimum_norm(self):
        B = configuration_matrix()
        target = [7, -3, 5, 0.4, -0.5, 1]
        forces = allocate_thrust(B, target)
        assert_allclose(B @ forces, target, atol=1e-10, rtol=0)
        # Two independent zero-wrench patterns span this geometry's null space.
        for pattern in ([1, 1, -1, -1, 0, 0, 0, 0], [0, 0, 0, 0, 1, 1, 1, 1]):
            assert_allclose(B @ pattern, 0, atol=1e-10)
            assert_allclose(forces @ pattern, 0, atol=1e-10)

    def test_invalid_inputs(self):
        B = configuration_matrix()
        for matrix, target in [(B[:, :4], np.zeros(6)), (B, np.zeros(5)),
                               (B, np.full(6, np.nan))]:
            with self.assertRaises(ValueError):
                allocate_thrust(matrix, target)
