import unittest

import numpy as np

from attitude_simulation import attitude_example, attitude_moment


class TestAttitudeSimulation(unittest.TestCase):
    def test_yaw_error_wraps_through_180_degrees(self):
        for sign in (-1, 1):
            angles = np.deg2rad([0, 0, sign * 179])
            target = np.deg2rad([0, 0, -sign * 179])
            moment = attitude_moment(angles, np.zeros(3), target, np.ones(3), np.ones(3))
            np.testing.assert_allclose(moment, [0, 0, sign*np.deg2rad(2)], atol=1e-12)

    def test_joint_attitude_tracking_respects_motor_limits(self):
        time, states, thrust, target = attitude_example()
        self.assertAlmostEqual(np.abs(thrust[0]).max(), 2.0)
        self.assertLessEqual(np.abs(thrust).max(), 2 + 1e-12)
        error = np.rad2deg(states[time >= 5, 3:6] - target)
        self.assertLess(np.abs(error).max(), 0.2)
        np.testing.assert_allclose(states[:, :3], 0, atol=1e-10, rtol=0)
