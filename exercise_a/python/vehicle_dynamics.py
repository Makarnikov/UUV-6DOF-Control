"""Stationary-water 6-DOF model with diagonal inertia at the center of gravity."""

from dataclasses import dataclass

import numpy as np

from hydrodynamic_damping import damping_term
from hydrostatics import restoring_vector
from kinematics import pose_rate


@dataclass(frozen=True)
class VehicleParameters:
    """SI parameters. BODY origin is the center of gravity.

    inertia contains principal moments in kg m². added_inertia matches
    [u, v, w, p, q, r], with kg for translation and kg m² for rotation.
    """

    mass: float
    inertia: tuple[float, float, float]
    added_inertia: tuple[float, float, float, float, float, float]
    fluid_density: float
    displaced_volume: float
    center_of_buoyancy: tuple[float, float, float]
    linear_damping: tuple[float, float, float, float, float, float]
    quadratic_damping: tuple[float, float, float, float, float, float]


def state_rate(state, wrench, parameters):
    """Return [eta_dot, nu_dot] for state [eta, nu] and a BODY CG wrench (N, N m)."""
    state = np.asarray(state, dtype=float)
    wrench = np.asarray(wrench, dtype=float)
    if state.shape != (12,) or wrench.shape != (6,):
        raise ValueError("Expected a 12-component state and a 6-component wrench")
    if not np.isfinite(state).all() or not np.isfinite(wrench).all():
        raise ValueError("State and wrench must be finite")

    rigid_inertia = np.array([parameters.mass] * 3 + list(parameters.inertia), dtype=float)
    added_inertia = np.asarray(parameters.added_inertia, dtype=float)
    if (rigid_inertia.shape != (6,) or added_inertia.shape != (6,)
            or not np.isfinite(rigid_inertia).all() or not np.isfinite(added_inertia).all()
            or np.any(rigid_inertia <= 0) or np.any(added_inertia < 0)):
        raise ValueError("Expected positive rigid inertia and nonnegative added inertia")

    angles = state[3:6]
    velocity = state[6:]
    linear_velocity, angular_velocity = velocity[:3], velocity[3:]
    total_inertia = rigid_inertia + added_inertia
    linear_momentum, angular_momentum = np.split(total_inertia * velocity, 2)
    coriolis_term = np.concatenate((
        np.cross(angular_velocity, linear_momentum),
        np.cross(linear_velocity, linear_momentum) + np.cross(angular_velocity, angular_momentum),
    ))
    damping = damping_term(velocity, parameters.linear_damping, parameters.quadratic_damping)
    restoring = restoring_vector(angles, parameters.mass, parameters.fluid_density,
                                 parameters.displaced_volume, (0, 0, 0),
                                 parameters.center_of_buoyancy)
    acceleration = (wrench - coriolis_term - damping - restoring) / total_inertia
    return np.concatenate((pose_rate(angles, velocity), acceleration))
