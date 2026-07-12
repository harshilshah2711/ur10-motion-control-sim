"""Solve inverse kinematics for the demo Cartesian target."""

import numpy as np

from ..config import TARGET_EULER_ZYZ, TARGET_TRANSLATION
from ..kinematics import forward_kinematics, inverse_kinematics, make_pose


def solve_target():
    """Return the IK configuration for the Cartesian target plus solver diagnostics."""
    target_pose = make_pose(TARGET_TRANSLATION, TARGET_EULER_ZYZ)
    q0_guess = np.array([0.0, -1.0, 1.0, 0.0, 1.0, 0.0])
    q_target, ik_info = inverse_kinematics(target_pose, q0_guess)
    # Each joint transform is 2*pi-periodic, so wrapping to (-pi, pi] keeps the
    # pose identical while avoiding gratuitous multi-turn joint motion.
    q_target = (q_target + np.pi) % (2 * np.pi) - np.pi
    reached = forward_kinematics(q_target)
    ik_info["pos_residual"] = float(np.linalg.norm(reached[:3, 3] - target_pose[:3, 3]))
    return q_target, ik_info
