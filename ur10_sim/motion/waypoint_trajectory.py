"""Build the quintic trajectory from home to the IK target to the final config."""

import numpy as np

from ..config import MID_VELOCITY, Q_FINAL, Q_HOME, WAYPOINT_TIMES
from ..trajectory import QuinticTrajectory


def waypoint_trajectory(q_target, prescribe_mid_velocity=False):
    """Build a quintic trajectory from home to the IK target to the final config.

    With `prescribe_mid_velocity` the middle waypoint gets MID_VELOCITY, so joints 1
    and 4 pass through it without stopping. Otherwise every waypoint velocity is
    zero, so the arm stops at each configuration, like a series of separate
    point-to-point moves.
    """
    waypoints = np.vstack([Q_HOME, q_target, Q_FINAL])
    velocities = np.zeros_like(waypoints)
    if prescribe_mid_velocity:
        velocities[1] = MID_VELOCITY
    return QuinticTrajectory(waypoints, WAYPOINT_TIMES, velocities=velocities)
