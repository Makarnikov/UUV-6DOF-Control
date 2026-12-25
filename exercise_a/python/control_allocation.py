"""Unconstrained allocation for a static BODY-frame simulation."""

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
