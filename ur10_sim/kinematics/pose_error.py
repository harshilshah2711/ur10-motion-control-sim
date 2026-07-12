"""Pose error twist between two homogeneous transforms."""

import numpy as np
from scipy.spatial.transform import Rotation


def pose_error(T_current, T_target):
    """6-vector twist error [position; axis-angle orientation] from current to target."""
    p_err = T_target[:3, 3] - T_current[:3, 3]
    R_err = T_target[:3, :3] @ T_current[:3, :3].T
    o_err = Rotation.from_matrix(R_err).as_rotvec()
    return np.concatenate([p_err, o_err])
