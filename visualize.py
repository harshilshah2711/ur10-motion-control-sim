"""Render 3D animations of the UR10 tracking each demo motion.

Run:  python visualize.py

Produces, in results/ :
  ptp_animation.gif         point-to-point sequence: home -> IK target -> final
  waypoints_animation.gif   through-waypoints (sweep through the intermediate one)
"""

import os

from ur10_sim.motion import solve_target, waypoint_trajectory
from ur10_sim.viz import make_animation

RESULTS_DIR = os.path.join(os.path.dirname(__file__), "results")


def main():
    q_target, _ = solve_target()

    print("Rendering animations:")
    # Point-to-point: discrete moves that fully stop at each configuration
    # (zero velocity at every waypoint == the arm halts at target before going on).
    make_animation(
        waypoint_trajectory(q_target, prescribe_mid_velocity=False),
        title="point-to-point sequence (stop at each)",
        out_path=os.path.join(RESULTS_DIR, "ptp_animation.gif"),
    )
    # Through waypoints: joints 1 and 4 sweep through the intermediate waypoint
    # without stopping (prescribed non-zero waypoint velocity).
    make_animation(
        waypoint_trajectory(q_target, prescribe_mid_velocity=True),
        title="motion through waypoints",
        out_path=os.path.join(RESULTS_DIR, "waypoints_animation.gif"),
    )


if __name__ == "__main__":
    main()
