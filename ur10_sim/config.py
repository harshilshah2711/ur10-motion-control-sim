"""Scenario constants shared by the motion builders, figures and animations.

Mirrors the study in the original TU Dortmund exercise: a Cartesian target is
reached with numerical IK, then that configuration is used as the intermediate
waypoint of a  home -> IK target -> final  trajectory.
"""

import numpy as np

# Fixed configurations: home and a final "reversal" configuration.
Q_HOME = np.zeros(6)
Q_FINAL = np.array([-1.0, 0.0, -1.0, 1.0, 0.0, 2.0])

# Cartesian target: translation + intrinsic ZYZ Euler orientation (from the exercise).
TARGET_TRANSLATION = np.array([0.6, 0.0, 1.0])
TARGET_EULER_ZYZ = np.array([np.pi / 4, np.pi / 4, -np.pi / 4])

# Waypoint timing (s).
WAYPOINT_TIMES = np.array([0.0, 2.5, 6.0])

# A non-zero velocity through the intermediate waypoint so joints 1 and 4 pass
# through it smoothly instead of momentarily stopping.
MID_VELOCITY = np.array([-0.4, 0.0, 0.0, -0.3, 0.0, 0.0])
