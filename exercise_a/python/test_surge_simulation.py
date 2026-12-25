import unittest

import numpy as np

from surge_simulation import surge_example


class TestSurgeSimulation(unittest.TestCase):
    def test_full_trajectory_matches_analytical_surge(self):
        time, states, position, velocity = surge_example()
        self.assertAlmostEqual(time[-1], 10.0)
        np.testing.assert_allclose(states[:, 0], position, atol=1e-8, rtol=0)
        np.testing.assert_allclose(states[:, 6], velocity, atol=1e-8, rtol=0)
        np.testing.assert_allclose(np.delete(states, [0, 6], axis=1), 0,
                                   atol=1e-10, rtol=0)
