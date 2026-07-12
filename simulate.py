"""Solve IK and generate the trajectory result figures.

Run:  python simulate.py

Produces, in results/ :
  ptp_motion.png         point-to-point sequence, stopping fully at each waypoint
  waypoints_motion.png   motion through the intermediate waypoint without stopping

Each figure stacks joint positions (top) and joint velocities (bottom), matching
the joint-state / joint-velocity plots produced by the original ROS study.
"""

import os

import numpy as np

from ur10_sim.config import Q_FINAL, Q_HOME, WAYPOINT_TIMES
from ur10_sim.motion import solve_target, waypoint_trajectory
from ur10_sim.viz import plot_states_velocities

RESULTS_DIR = os.path.join(os.path.dirname(__file__), "results")


def main():
    q_target, info = solve_target()
    print("Inverse kinematics (damped least squares / Levenberg-Marquardt)")
    print(f"  converged     : {info['converged']}")
    print(f"  iterations    : {info['iterations']}")
    print(f"  pose error    : {info['final_error']:.3e}")
    print(f"  position resid: {info['pos_residual']:.3e} m")
    print(f"  q_target (rad): {np.array2string(q_target, precision=3)}\n")

    print("Rendering figures:")
    waypoints = np.vstack([Q_HOME, q_target, Q_FINAL])

    # 1. Point-to-point sequence: zero waypoint velocity -> the arm fully stops at
    #    each configuration (every joint velocity crosses zero at the mid waypoint).
    plot_states_velocities(
        waypoint_trajectory(q_target, prescribe_mid_velocity=False),
        title="Point-to-Point Sequence (stop at each waypoint)",
        out_path=os.path.join(RESULTS_DIR, "ptp_motion.png"),
        waypoint_times=WAYPOINT_TIMES,
        waypoints=waypoints,
        waypoint_velocities=np.zeros((3, 6)),
    )

    # 2. Through-waypoints: prescribed velocity at the intermediate waypoint, so
    #    joints 1 and 4 sweep through it without stopping.
    traj_smooth = waypoint_trajectory(q_target, prescribe_mid_velocity=True)
    mid_vel = np.vstack([np.zeros(6), traj_smooth.velocities[1], np.zeros(6)])
    plot_states_velocities(
        traj_smooth,
        title="Motion Through Waypoints (sweep through)",
        out_path=os.path.join(RESULTS_DIR, "waypoints_motion.png"),
        waypoint_times=WAYPOINT_TIMES,
        waypoints=waypoints,
        waypoint_velocities=mid_vel,
    )


if __name__ == "__main__":
    main()
