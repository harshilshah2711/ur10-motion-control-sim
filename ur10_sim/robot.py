"""UR10 robot definition: Denavit-Hartenberg parameters and joint names.

Source: Universal Robots published DH table for the UR10. `theta` is the joint
variable; (a, d, alpha) are the fixed link parameters.
"""

import numpy as np

DH_A = np.array([0.0, -0.612, -0.5723, 0.0, 0.0, 0.0])
DH_D = np.array([0.1273, 0.0, 0.0, 0.163941, 0.1157, 0.0922])
DH_ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])

N_JOINTS = 6
JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
