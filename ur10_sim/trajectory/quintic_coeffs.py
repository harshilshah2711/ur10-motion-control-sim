"""Quintic (5th-order) polynomial coefficients for a single segment."""

import numpy as np


def quintic_coeffs(q0, qf, v0, vf, a0, af, T):
    """Coefficients c0..c5 of q(t) = sum c_k t^k for boundary conditions on [0, T].

    All arguments are arrays over the joints; returns an (n_joints, 6) array.
    """
    q0, qf, v0, vf, a0, af = (np.asarray(x, float) for x in (q0, qf, v0, vf, a0, af))
    c0 = q0
    c1 = v0
    c2 = a0 / 2.0
    c3 = (20 * (qf - q0) - (8 * vf + 12 * v0) * T - (3 * a0 - af) * T ** 2) / (2 * T ** 3)
    c4 = (30 * (q0 - qf) + (14 * vf + 16 * v0) * T + (3 * a0 - 2 * af) * T ** 2) / (2 * T ** 4)
    c5 = (12 * (qf - q0) - (6 * vf + 6 * v0) * T - (a0 - af) * T ** 2) / (2 * T ** 5)
    return np.stack([c0, c1, c2, c3, c4, c5], axis=1)
