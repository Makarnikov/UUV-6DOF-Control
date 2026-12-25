"""Hydrostatics for a fully submerged rigid body in uniform fluid."""

import numpy as np

from rotation_matrix import rotation_body_to_ned


def restoring_vector(angles, mass, fluid_density, displaced_volume, center_of_gravity,
                     center_of_buoyancy, gravity=9.81):
    """Return Fossen's g(eta) in FRD (N, N m).

    Angles are (roll, pitch, yaw) in rad. Both centers are FRD offsets
    in m from the same body origin. Mass is in kg, density in kg/m³,
    and displaced volume in m³.
    """
    ned_to_body = rotation_body_to_ned(*angles).T
    down_body = ned_to_body @ [0.0, 0.0, 1.0]
    weight = mass * gravity * down_body
    buoyancy = -fluid_density * gravity * displaced_volume * down_body
    moment = np.cross(center_of_gravity, weight) + np.cross(center_of_buoyancy, buoyancy)
    return -np.concatenate((weight + buoyancy, moment))
