import unittest

import numpy as np

from rotation_matrix import rotation_body_to_ned
from uuv_geometry import build_vehicle, rotate_faces


class TestVehicleGeometry(unittest.TestCase):
    def test_yaw_maps_forward_to_east(self):
        faces, _ = build_vehicle()
        points = np.vstack(faces)
        rotated = rotate_faces(faces, rotation_body_to_ned(0, 0, np.pi / 2))
        expected = np.column_stack((-points[:, 1], points[:, 0], points[:, 2]))
        np.testing.assert_allclose(np.vstack(rotated), expected, atol=1e-12)

    def test_rigid_rotation(self):
        faces, _ = build_vehicle()
        R = rotation_body_to_ned(*np.deg2rad([30, 20, 45]))
        rotated = rotate_faces(faces, R)
        for before, after in zip(faces, rotated):
            edges = np.diff(before, axis=0)
            moved = np.diff(after, axis=0)
            np.testing.assert_allclose(np.linalg.norm(edges, axis=1),
                                       np.linalg.norm(moved, axis=1), atol=1e-12)
