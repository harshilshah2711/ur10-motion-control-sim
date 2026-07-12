"""Shared constants for the demo motion.

Holds the home and final joint configurations, the Cartesian target the arm reaches
with IK, and the waypoint timing. The target ends up as the middle waypoint of a
home to target to final trajectory.
"""

import numpy as np

# Where the arm starts, and a final configuration to finish at.
Q_HOME = np.zeros(6)
Q_FINAL = np.array([-1.0, 0.0, -1.0, 1.0, 0.0, 2.0])

# The Cartesian target: a position plus a ZYZ Euler orientation (from the exercise).
TARGET_TRANSLATION = np.array([0.6, 0.0, 1.0])
TARGET_EULER_ZYZ = np.array([np.pi / 4, np.pi / 4, -np.pi / 4])

# Times (in seconds) at which the arm should reach each waypoint.
WAYPOINT_TIMES = np.array([0.0, 2.5, 6.0])

# A velocity to apply at the middle waypoint so joints 1 and 4 pass through it
# smoothly instead of stopping there.
MID_VELOCITY = np.array([-0.4, 0.0, 0.0, -0.3, 0.0, 0.0])
