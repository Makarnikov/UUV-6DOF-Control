import unittest

import numpy as np

from roll_simulation import roll_example


class TestRollSimulation(unittest.TestCase):
    def test_saturated_roll_step_stays_on_axis_and_settles(self):
        time, active, forces = roll_example()
        _, passive, _ = roll_example(active=False)
        self.assertAlmostEqual(np.max(np.abs(forces[0])), 2)
        self.assertLessEqual(np.max(np.abs(forces)), 2 + 1e-12)
        np.testing.assert_allclose(np.delete(active, [3, 9], axis=1), 0, atol=1e-10, rtol=0)
        active_roll = np.rad2deg(active[:, 3])
        passive_roll = np.rad2deg(passive[:, 3])
        self.assertLess(abs(active_roll[time >= 2]).max(), 0.1)
        self.assertLess(abs(active_roll.min()), abs(passive_roll.min()))
