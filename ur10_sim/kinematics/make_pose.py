"""Build a homogeneous pose from a translation and Euler angles."""

import numpy as np
from scipy.spatial.transform import Rotation


def make_pose(translation, euler_zyz):
    """Build a 4x4 pose from a translation and intrinsic ZYZ Euler angles (radians)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("ZYZ", euler_zyz).as_matrix()
    T[:3, 3] = translation
    return T
