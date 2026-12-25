"""Static point-force model for PX4 Classic BlueROV2 Heavy. See DESIGN.md."""

import numpy as np


def thruster_geometry():
    """Return FRD positions (m) and positive thrust unit vectors, channels 0..7."""
    positions = np.array([
        [0.14, 0.10, 0], [0.14, -0.10, 0],
        [-0.14, 0.10, 0], [-0.14, -0.10, 0],
        [0.12, 0.22, -0.06], [0.12, -0.22, -0.06],
        [-0.12, 0.22, -0.06], [-0.12, -0.22, -0.06],
    ])
    directions = np.array([
        [1, -1, 0], [1, 1, 0], [1, 1, 0], [1, -1, 0],
        [0, 0, -1], [0, 0, 1], [0, 0, 1], [0, 0, -1],
    ], dtype=float)
    directions[:4] /= np.sqrt(2)
    return positions, directions


def configuration_matrix():
    """Map signed thrust (N) to [X,Y,Z,K,M,N] (N, N m) at base_link."""
    positions, directions = thruster_geometry()
    moments = np.cross(positions, directions)
    return np.vstack((directions.T, moments.T))
