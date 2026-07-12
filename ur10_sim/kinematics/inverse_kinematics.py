"""Damped-least-squares (Levenberg-Marquardt) inverse kinematics."""

import numpy as np

from .forward_kinematics import forward_kinematics
from .geometric_jacobian import geometric_jacobian
from .pose_error import pose_error


def inverse_kinematics(T_target, q0, max_iters=200, tol=1e-6, damping=0.05):
    """Damped-least-squares (Levenberg-Marquardt) inverse kinematics.

    Takes the step  q <- q + J^T (J J^T + lambda^2 I)^-1 e  over and over until the
    pose error e (position and axis-angle orientation) drops below `tol`. The damping
    keeps the step stable near singularities.
    """
    q = np.array(q0, dtype=float)
    history = []
    err_norm = np.inf
    it = 0
    for it in range(max_iters):
        e = pose_error(forward_kinematics(q), T_target)
        err_norm = np.linalg.norm(e)
        history.append(err_norm)
        if err_norm < tol:
            break
        J = geometric_jacobian(q)
        JJt = J @ J.T + (damping ** 2) * np.eye(6)
        q = q + J.T @ np.linalg.solve(JJt, e)

    info = {
        "iterations": it + 1,
        "final_error": err_norm,
        "converged": bool(err_norm < tol),
        "history": np.array(history),
    }
    return q, info
