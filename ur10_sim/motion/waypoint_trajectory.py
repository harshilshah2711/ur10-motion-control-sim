"""Build the home -> IK target -> final quintic trajectory."""

import numpy as np

from ..config import MID_VELOCITY, Q_FINAL, Q_HOME, WAYPOINT_TIMES
from ..trajectory import QuinticTrajectory


def waypoint_trajectory(q_target, prescribe_mid_velocity=False):
    """Quintic through home -> IK target -> final configuration.

    With `prescribe_mid_velocity` the intermediate waypoint carries MID_VELOCITY,
    so joints 1 and 4 sweep through it smoothly (motion *through* the waypoint).
    Otherwise all waypoint velocities are zero and every joint fully stops at each
    configuration -- i.e. a sequence of discrete point-to-point moves.
    """
    waypoints = np.vstack([Q_HOME, q_target, Q_FINAL])
    velocities = np.zeros_like(waypoints)
    if prescribe_mid_velocity:
        velocities[1] = MID_VELOCITY
    return QuinticTrajectory(waypoints, WAYPOINT_TIMES, velocities=velocities)
