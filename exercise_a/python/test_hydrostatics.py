import unittest

import numpy as np

from hydrostatics import restoring_vector


class TestHydrostatics(unittest.TestCase):
    def test_excess_weight_at_level(self):
        actual = restoring_vector((0, 0, 0), 11, 1000, 0.010, (0, 0, 0), (0, 0, 0))
        np.testing.assert_allclose(actual, [0, 0, -9.81, 0, 0, 0], atol=1e-12)

    def test_neutral_buoyancy_and_restoring_moments(self):
        stiffness = 11 * 9.81 * 0.05
        for angles, moments in [
            ((0, 0, 0), [0, 0, 0]),
            ((np.pi/6, 0, 0), [stiffness/2, 0, 0]),
            ((0, np.pi/6, 0), [0, stiffness/2, 0]),
            ((np.pi/6, np.pi/6, np.pi/3),
             [stiffness*np.sqrt(3)/4, stiffness/2, 0]),
        ]:
            with self.subTest(angles=angles):
                actual = restoring_vector(angles, 11, 1000, 0.011,
                                          (0, 0, 0), (0, 0, -0.05))
                np.testing.assert_allclose(actual, [0, 0, 0, *moments], atol=1e-12)

    def test_nonvertical_buoyancy_center(self):
        actual = restoring_vector((0, 0, 0), 11, 1000, 0.011,
                                  (0, 0, 0), (0.1, 0.2, -0.05))
        np.testing.assert_allclose(actual, [0, 0, 0, 21.582, -10.791, 0], atol=1e-12)
