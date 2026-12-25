import unittest

import numpy as np

from kinematics import pose_rate


class TestKinematics(unittest.TestCase):
    def test_zero_attitude(self):
        velocity = [1, -2, 3, 0.1, 0.2, -0.3]
        np.testing.assert_allclose(pose_rate([0, 0, 0], velocity), velocity, atol=1e-12)

    def test_rolled_body_axis(self):
        result = pose_rate([np.pi / 2, 0, 0], [0, 0, 0, 0, 0, 1])
        np.testing.assert_allclose(result, [0, 0, 0, 0, -1, 0], atol=1e-12)

    def test_forward_velocity_with_east_heading(self):
        result = pose_rate([0, 0, np.pi / 2], [2, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(result, [0, 2, 0, 0, 0, 0], atol=1e-12)

    def test_pitch_singularity(self):
        for theta in (np.pi / 2, -np.pi / 2, np.pi / 2 - 1e-8):
            with self.subTest(theta=theta), self.assertRaises(ValueError):
                pose_rate([0, theta, 0], [0] * 6)

    def test_pitched_body_yaw_rate(self):
        result = pose_rate([0, np.pi / 6, 0], [0, 0, 0, 0, 0, 1])
        np.testing.assert_allclose(result[3:], [1/np.sqrt(3), 0, 2/np.sqrt(3)],
                                   atol=1e-12)
