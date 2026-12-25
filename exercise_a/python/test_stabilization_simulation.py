import unittest

import numpy as np

from stabilization_simulation import stabilization_example


class TestStabilizationSimulation(unittest.TestCase):
    def test_depth_and_attitude_share_bounded_thrust(self):
        time, states, thrust = stabilization_example()
        self.assertAlmostEqual(np.max(np.abs(thrust[0])), 2)
        self.assertLessEqual(np.max(np.abs(thrust)), 2 + 1e-12)
        self.assertLess(np.max(np.abs(states[time >= 22, 2] - 2)), 0.01)
        error = np.rad2deg(states[time >= 10, 3:6]) - [0, 0, 45]
        self.assertLess(np.max(np.abs(error)), 0.2)

    def test_surge_and_sway_track_while_depth_and_attitude_hold(self):
        time, states, thrust = stabilization_example(planar_reference=(0.4, -0.2))
        settled = states[time >= 22]
        np.testing.assert_allclose(settled[:, 6] - 0.4, 0, atol=0.005, rtol=0)
        np.testing.assert_allclose(settled[:, 7] + 0.2, 0, atol=0.005, rtol=0)
        np.testing.assert_allclose(settled[:, 2] - 2, 0, atol=0.01, rtol=0)
        error = np.rad2deg(settled[:, 3:6]) - [0, 0, 45]
        self.assertLess(np.abs(error).max(), 0.2)
        self.assertAlmostEqual(np.abs(thrust).max(), 2.0)
