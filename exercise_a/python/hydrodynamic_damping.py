"""Diagonal linear and quadratic damping in BODY-FRD."""

import numpy as np


def damping_term(relative_velocity, linear, quadratic):
    """Return D(nu_r) nu_r in N and N m, in Fossen's left-hand convention.

    Supply six body-relative velocities in m/s and rad/s and six
    nonnegative coefficients per damping order. Coefficients have units
    of the corresponding force or moment divided by velocity to that order.
    """
    velocity, linear, quadratic = (
        np.asarray(values, dtype=float) for values in (relative_velocity, linear, quadratic)
    )
    for values in (velocity, linear, quadratic):
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError("Expected finite vectors with six components")
    if np.any(linear < 0) or np.any(quadratic < 0):
        raise ValueError("Damping coefficients must be nonnegative")
    return (linear + quadratic * np.abs(velocity)) * velocity
