"""Cumulative link frames of the UR10 from the base to the flange."""

import numpy as np

from ..robot import DH_A, DH_ALPHA, DH_D, N_JOINTS
from .dh_transform import dh_transform


def link_frames(q):
    """Cumulative transforms of every frame: base (index 0) through the flange (index 6)."""
    frames = [np.eye(4)]
    T = np.eye(4)
    for i in range(N_JOINTS):
        T = T @ dh_transform(DH_A[i], DH_D[i], DH_ALPHA[i], q[i])
        frames.append(T.copy())
    return frames
