import unittest

import numpy as np

from depth_simulation import depth_example, update_integral_force


class TestDepthIntegral(unittest.TestCase):
    def test_conditional_integration_in_both_directions(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.assertEqual(update_integral_force(2, sign, 10*sign, 8*sign), 2)
                self.assertEqual(update_integral_force(2, -sign, 10*sign, 8*sign), 2-sign)
        self.assertEqual(update_integral_force(2, 1, 5, 5), 3)

    def test_sustained_disturbance_with_limits(self):
        options = dict(thrust_limit=2, constant_disturbance=True)
        _, pd, _, reference = depth_example(**options)
        _, pid, commands, _ = depth_example(**options, ki=4)
        self.assertAlmostEqual(pd[-1, 2] - reference, 2 / 13, places=5)
        self.assertLess(abs(pid[-1, 2] - reference), 0.005)
        self.assertAlmostEqual(commands[0], 8)
        self.assertLessEqual(np.max(abs(commands)), 8 + 1e-12)
        self.assertAlmostEqual(commands[-1], -6.905, places=2)
