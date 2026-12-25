"""BlueROV2 Heavy point-force layouts at their respective moment origins."""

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


def heavy_configuration():
    """CLASS-Lab Heavy geometry in FRD about the URDF inertial origin."""
    # FLU link coordinates in metres, with positive axes from TAM.yaml.
    positions = np.array([
        [0.1355, -0.1, -0.067], [0.1355, 0.1, -0.067],
        [-0.1475, -0.1, -0.067], [-0.1475, 0.1, -0.067],
        [0.12, -0.218, 0], [0.12, 0.218, 0],
        [-0.12, -0.218, 0], [-0.12, 0.218, 0],
    ])
    directions = np.array([
        [1, 1, 0], [1, -1, 0], [-1, 1, 0], [-1, -1, 0],
        [0, 0, 1], [0, 0, 1], [0, 0, 1], [0, 0, 1],
    ], dtype=float)
    directions[:4] /= np.sqrt(2)
    positions = (positions - [0, 0, -0.067]) * [1, -1, -1]
    directions *= [1, -1, -1]
    return np.vstack((directions.T, np.cross(positions, directions).T))
