"""Geometric Jacobian of the UR10, assembled from the link frames."""

import numpy as np

from ..robot import N_JOINTS
from .link_frames import link_frames


def geometric_jacobian(q):
    """6x6 geometric Jacobian [linear; angular] in the base frame."""
    frames = link_frames(q)
    p_e = frames[-1][:3, 3]
    J = np.zeros((6, N_JOINTS))
    for i in range(N_JOINTS):
        z = frames[i][:3, 2]  # axis of joint i+1, expressed in the base frame
        p = frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_e - p)
        J[3:, i] = z
    return J
