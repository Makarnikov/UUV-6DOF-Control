"""Run with python -m unittest discover -s exercise_a/python from the project root."""

import unittest

import numpy as np
from numpy.testing import assert_allclose

from rotation_matrix import rotation_body_to_ned, rotation_x, rotation_y, rotation_z


class TestRotationMatrix(unittest.TestCase):
    def test_roll(self):
        rotated = rotation_x(np.deg2rad(90)) @ [0, 1, 0]
        assert_allclose(rotated, [0, 0, 1], atol=1e-10, rtol=0)

    def test_pitch(self):
        rotated = rotation_y(np.deg2rad(90)) @ [1, 0, 0]
        assert_allclose(rotated, [0, 0, -1], atol=1e-10, rtol=0)

    def test_yaw(self):
        rotated = rotation_z(np.deg2rad(90)) @ [1, 0, 0]
        assert_allclose(rotated, [0, 1, 0], atol=1e-10, rtol=0)

    def test_identity(self):
        R_b_n = rotation_body_to_ned(0, 0, 0)
        assert_allclose(R_b_n, np.eye(3), atol=1e-10, rtol=0)

    def test_known_heading(self):
        R_b_n = rotation_body_to_ned(0, 0, np.deg2rad(90))
        expected = np.array([
            [0, -1, 0],
            [1, 0, 0],
            [0, 0, 1]
        ])
        assert_allclose(R_b_n, expected, atol=1e-10, rtol=0)

    def test_combined_rotation(self):
        # Forward -> east, right -> down, down -> north.
        R_b_n = rotation_body_to_ned(np.deg2rad(90), 0, np.deg2rad(90))
        expected = np.array([
            [0, 0, 1],
            [1, 0, 0],
            [0, 1, 0]
        ])
        assert_allclose(R_b_n, expected, atol=1e-10, rtol=0)


class TestRotationProperties(unittest.TestCase):
    def setUp(self):
        phi, theta, psi = np.deg2rad([30, 20, 45])
        self.R_b_n = rotation_body_to_ned(phi, theta, psi)

    def test_orthogonality(self):
        R = self.R_b_n
        assert_allclose(R.T @ R, np.eye(3), atol=1e-10, rtol=0)

    def test_determinant(self):
        assert_allclose(np.linalg.det(self.R_b_n), 1.0, atol=1e-10, rtol=0)

    def test_inverse_transformation(self):
        velocity_body = np.array([2.0, 1.0, -0.5])  # FRD, m/s
        velocity_ned = self.R_b_n @ velocity_body
        recovered = self.R_b_n.T @ velocity_ned
        assert_allclose(recovered, velocity_body, atol=1e-10, rtol=0)

    def test_norm_preservation(self):
        velocity_body = np.array([2.0, 1.0, -0.5])  # FRD, m/s
        velocity_ned = self.R_b_n @ velocity_body
        assert_allclose(
            np.linalg.norm(velocity_ned), np.linalg.norm(velocity_body),
            atol=1e-10, rtol=0
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
