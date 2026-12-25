import unittest

import numpy as np

from depth_simulation import depth_example, heave_command


class TestDepthSimulation(unittest.TestCase):
    def test_hover_feedforward_and_direction(self):
        self.assertAlmostEqual(heave_command(2, 0, 2, 13, 18, -4.905), -4.905)
        self.assertGreater(heave_command(1, 0, 2, 13, 18, -4.905), 0)

    def test_nominal_tracks_critically_damped_reference(self):
        time, states, commands, reference = depth_example(with_disturbance=False)
        analytical = reference - (1 + time) * np.exp(-time)
        np.testing.assert_allclose(states[:, 2], analytical, atol=0.004, rtol=0)
        self.assertLess(abs(commands[-1] + 4.905), 0.01)

    def test_recovers_after_downward_pulse(self):
        _, states, _, reference = depth_example()
        self.assertGreater(states[:, 2].max(), reference + 0.05)
        self.assertLess(abs(states[-1, 2] - reference), 0.01)
        np.testing.assert_allclose(np.delete(states, [2, 8], axis=1), 0,
                                   atol=1e-10, rtol=0)
