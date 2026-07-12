"""Forward kinematics: the UR10 end-effector (flange) pose."""

from .link_frames import link_frames


def forward_kinematics(q):
    """End-effector (flange) pose as a 4x4 homogeneous transform."""
    return link_frames(q)[-1]
