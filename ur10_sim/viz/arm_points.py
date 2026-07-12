"""Link-frame origins of the arm, for 3D plotting."""

import numpy as np

from ..kinematics import link_frames


def arm_points(q):
    """Origins of every link frame, from the base to the flange, as a (7, 3) array."""
    return np.array([f[:3, 3] for f in link_frames(q)])
