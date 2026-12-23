import numpy as np


def rotation_x(phi):    # Roll Rotation

    c = np.cos(phi)
    s = np.sin(phi)

    Rx = np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s, c]
    ])

    return Rx

def rotation_y(theta):    # Pitch Rotation

    c = np.cos(theta)
    s = np.sin(theta)

    Ry = np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])

    return Ry

def rotation_z(psi):    # Yaw Rotation

    c = np.cos(psi)
    s = np.sin(psi)

    Rz = np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1]
    ])

    return Rz

def rotation_body_to_ned(phi, theta, psi):     # Transforming from BODY to NED

    Rx = rotation_x(phi)
    Ry = rotation_y(theta)
    Rz = rotation_z(psi)

    R_b_n = Rz @ Ry @ Rx

    return R_b_n
