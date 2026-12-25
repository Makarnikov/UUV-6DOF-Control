import unittest

import numpy as np

from control_allocation import allocate_available_thrust
from stabilization_simulation import stabilization_example
from thruster_geometry import configuration_matrix


class TestThrusterFailure(unittest.TestCase):
    def test_each_single_failure_preserves_unconstrained_rank(self):
        B = configuration_matrix()
        target = np.array([0.3, -0.2, 0.5, 0.03, -0.01, 0.02])
        for failed in range(8):
            with self.subTest(failed=failed):
                available = np.arange(8) != failed
                self.assertEqual(np.linalg.matrix_rank(B[:, available]), 6)
                forces = allocate_available_thrust(B, target, -2, 2, available)
                self.assertEqual(forces[failed], 0)
                np.testing.assert_allclose(B @ forces, target, atol=1e-12)

    def test_rejects_loss_of_horizontal_authority(self):
        with self.assertRaises(ValueError):
            allocate_available_thrust(configuration_matrix(), np.zeros(6), -2, 2,
                                      np.arange(8) >= 4)

    def test_tracking_after_first_thruster_failure(self):
        time, states, thrust = stabilization_example(
            planar_reference=(0.4, -0.2), failed_thruster=1
        )
        self.assertGreater(abs(thrust[499, 0]), 0.01)
        np.testing.assert_array_equal(thrust[500:, 0], 0)
        self.assertLessEqual(np.abs(thrust).max(), 2 + 1e-12)
        settled = states[time >= 22]
        np.testing.assert_allclose(settled[:, 6] - 0.4, 0, atol=0.005, rtol=0)
        np.testing.assert_allclose(settled[:, 7] + 0.2, 0, atol=0.005, rtol=0)
        np.testing.assert_allclose(settled[:, 2] - 2, 0, atol=0.01, rtol=0)
        self.assertLess(np.abs(np.rad2deg(settled[:, 3:6]) - [0, 0, 45]).max(), 0.2)
