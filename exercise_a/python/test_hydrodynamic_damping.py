import unittest

import numpy as np

from hydrodynamic_damping import damping_term


class TestHydrodynamicDamping(unittest.TestCase):
    def test_signed_linear_and_quadratic_terms(self):
        velocity = np.array([2, -2, 0, 0, 0, 0])
        damping = damping_term(velocity, [3] * 6, [4] * 6)
        np.testing.assert_allclose(damping, [22, -22, 0, 0, 0, 0], atol=1e-12)

    def test_rest_and_roll_demo(self):
        linear = [0, 0, 0, 0.45, 0, 0]
        np.testing.assert_allclose(damping_term([0]*6, linear, [0]*6), 0, atol=1e-12)
        np.testing.assert_allclose(-damping_term([0, 0, 0, 2, 0, 0], linear, [0]*6),
                                   [0, 0, 0, -0.9, 0, 0], atol=1e-12)

    def test_damping_removes_energy(self):
        velocity = np.array([1.2, -0.4, 0.1, -0.5, 0.8, -0.2])
        self.assertLess(velocity @ -damping_term(velocity, [1]*6, [2]*6), 0)

    def test_rejects_negative_coefficients(self):
        with self.assertRaises(ValueError):
            damping_term([0]*6, [-1]*6, [0]*6)
