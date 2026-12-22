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

if __name__ == "__main__":

    # Roll rotation test

    phi = np.deg2rad(90)

    Rx = rotation_x(phi)

    print(np.round(Rx, 4))

    vector_x = np.array([0, 1, 0])

    rotated_vector = Rx @ vector_x

    print("Original vector:", vector_x)
    print("Rotated vector:", np.round(rotated_vector, 4))

    expected = np.array([0, 0, 1])

    assert np.allclose(rotated_vector, expected)

    print("Rotation X test passed!")

    # Pitch rotation test

    theta = np.deg2rad(90)

    Ry = rotation_y(theta)

    vector_y = np.array([1, 0, 0])

    rotated_vector = Ry @ vector_y

    expected = np.array([0, 0, -1])

    assert np.allclose(rotated_vector, expected)

    print("Rotation Y test passed!")

    # Yaw rotation test

    psi = np.deg2rad(90)

    Rz = rotation_z(psi)

    vector_z = np.array([1, 0, 0])

    rotated_vector = Rz @ vector_z

    expected = np.array([0, 1, 0])

    assert np.allclose(rotated_vector, expected)

    print("Rotation Z test passed!")

    # Identity test

    phi = 0
    theta = 0
    psi = 0

    R_b_n = rotation_body_to_ned(phi, theta, psi)

    expected = np.eye(3)

    assert np.allclose(R_b_n, expected, atol=1e-10, rtol=0.0)

    print("Identity test passed!")

    # Known rotation test

    phi = 0
    theta = 0
    psi = np.deg2rad(90)

    R_b_n = rotation_body_to_ned(phi, theta, psi)

    expected = np.array([
        [0, -1, 0],
        [1, 0, 0],
        [0, 0, 1]
    ])

    assert np.allclose(R_b_n, expected, atol=1e-10, rtol=0.0)

    print("Known rotation test passed!")

    # Combined rotation test: forward -> east, right -> down, down -> north.
    phi = np.deg2rad(90)
    theta = 0
    psi = np.deg2rad(90)

    R_b_n = rotation_body_to_ned(phi, theta, psi)
    expected = np.array([
        [0, 0, 1],
        [1, 0, 0],
        [0, 1, 0]
    ])

    assert np.allclose(R_b_n, expected, atol=1e-10, rtol=0.0)

    print("Combined rotation test passed!")
