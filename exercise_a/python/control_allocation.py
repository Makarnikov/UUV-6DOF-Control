"""Static thrust allocation for a static BODY-frame simulation."""

import numpy as np


def allocate_thrust(B, tau_d):
    """Return minimum-norm signed forces (N) for a BODY wrench (N, N m)."""
    B = np.asarray(B, dtype=float)
    tau_d = np.asarray(tau_d, dtype=float)
    if B.ndim != 2 or B.shape[0] != 6 or tau_d.shape != (6,):
        raise ValueError("Expected a (6, m) matrix and a (6,) wrench")
    if not np.isfinite(B).all() or not np.isfinite(tau_d).all():
        raise ValueError("Allocation inputs must be finite")
    if np.linalg.matrix_rank(B) < 6:
        raise ValueError("Full wrench authority required for nominal allocation")
    return np.linalg.pinv(B) @ tau_d


def allocate_scaled_thrust(B, tau_d, force_min, force_max):
    """Scale nominal thrust uniformly into per-thruster bounds in N."""
    forces = allocate_thrust(B, tau_d)
    lower = np.broadcast_to(np.asarray(force_min, dtype=float), forces.shape)
    upper = np.broadcast_to(np.asarray(force_max, dtype=float), forces.shape)
    if not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError("Thrust limits must be finite")
    if np.any(lower > 0) or np.any(upper < 0):
        raise ValueError("Each thrust interval must include zero")
    scales = np.ones_like(forces)
    np.divide(upper, forces, out=scales, where=forces > upper)
    np.divide(lower, forces, out=scales, where=forces < lower)
    return forces * np.min(scales)


def allocate_available_thrust(B, tau_d, force_min, force_max, available):
    """Allocate over available channels and return zero on disabled channels."""
    B = np.asarray(B, dtype=float)
    available = np.asarray(available)
    if B.ndim != 2 or available.shape != (B.shape[1],) or available.dtype != bool:
        raise ValueError("Expected a boolean availability flag for each thruster")
    lower = np.broadcast_to(np.asarray(force_min, dtype=float), available.shape)
    upper = np.broadcast_to(np.asarray(force_max, dtype=float), available.shape)
    forces = np.zeros(available.size)
    forces[available] = allocate_scaled_thrust(
        B[:, available], tau_d, lower[available], upper[available]
    )
    return forces
