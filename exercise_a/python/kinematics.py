"""Fossen kinematics for NED position and ZYX Euler angles."""

import numpy as np

from rotation_matrix import rotation_body_to_ned


def euler_rate_matrix(phi, theta):
    """Map FRD angular velocity to ZYX Euler rates, both in rad/s."""
    c_theta = np.cos(theta)
    # Numerical guard for the Euler chart, not an operating attitude limit.
    if abs(c_theta) < 1e-6:
        raise ValueError("ZYX Euler rates are singular near pitch ±90 degrees")
    s_phi, c_phi = np.sin(phi), np.cos(phi)
    t_theta = np.sin(theta) / c_theta
    return np.array([
        [1, s_phi * t_theta, c_phi * t_theta],
        [0, c_phi, -s_phi],
        [0, s_phi / c_theta, c_phi / c_theta],
    ])


def pose_rate(angles, nu):
    """Return NED position rates (m/s) and Euler rates (rad/s).

    Angles are (roll, pitch, yaw) in rad. nu is FRD (u, v, w, p, q, r).
    """
    angles = np.asarray(angles, dtype=float)
    nu = np.asarray(nu, dtype=float)
    if angles.shape != (3,) or nu.shape != (6,):
        raise ValueError("Expected three Euler angles and six BODY velocities")
    if not np.isfinite(angles).all() or not np.isfinite(nu).all():
        raise ValueError("Kinematic inputs must be finite")
    phi, theta, psi = angles
    linear_rate = rotation_body_to_ned(phi, theta, psi) @ nu[:3]
    angular_rate = euler_rate_matrix(phi, theta) @ nu[3:]
    return np.concatenate((linear_rate, angular_rate))
