"""UR10 motion-control simulation: from-scratch kinematics and quintic trajectories.

The core kinematics/trajectory/motion API is re-exported here for convenience.
The plotting/animation helpers live in ``ur10_sim.viz`` and are imported from
there explicitly (they pull in matplotlib).
"""

from .kinematics import (
    dh_transform,
    forward_kinematics,
    geometric_jacobian,
    inverse_kinematics,
    link_frames,
    make_pose,
    pose_error,
)
from .trajectory import QuinticTrajectory, quintic_coeffs
from .motion import solve_target, waypoint_trajectory

__all__ = [
    "dh_transform",
    "forward_kinematics",
    "geometric_jacobian",
    "inverse_kinematics",
    "link_frames",
    "make_pose",
    "pose_error",
    "QuinticTrajectory",
    "quintic_coeffs",
    "solve_target",
    "waypoint_trajectory",
]
