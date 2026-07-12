"""Render a 3D animation of the UR10 tracking a trajectory."""

import os

import matplotlib

matplotlib.use("Agg")  # headless-safe backend
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (registers 3d projection)

from .arm_points import arm_points


def make_animation(traj, title, out_path, fps=25):
    """Save a 3D animation of the arm following `traj`.

    The end-effector leaves a fading trace behind it. `out_path` is where to write
    the GIF; the folder is created if it isn't there already.
    """
    t = np.arange(0.0, traj.duration + 1e-9, 1.0 / fps)
    configs = np.array([traj.sample(ti)[0] for ti in t])
    ee_path = np.array([arm_points(q)[-1] for q in configs])

    fig = plt.figure(figsize=(7, 7))
    ax = fig.add_subplot(111, projection="3d")

    reach = 1.3
    ax.set_xlim(-reach, reach)
    ax.set_ylim(-reach, reach)
    ax.set_zlim(0, 1.8)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title(f"UR10 {title}")
    ax.view_init(elev=22, azim=45)

    (link_line,) = ax.plot([], [], [], "-o", color="#1f77b4", lw=4, ms=6, mfc="#ff7f0e")
    (trace_line,) = ax.plot([], [], [], "-", color="#ff7f0e", lw=1.2, alpha=0.7)
    ax.plot([0], [0], [0], "ks", ms=8)  # base marker

    def update(i):
        pts = arm_points(configs[i])
        link_line.set_data(pts[:, 0], pts[:, 1])
        link_line.set_3d_properties(pts[:, 2])
        trace_line.set_data(ee_path[: i + 1, 0], ee_path[: i + 1, 1])
        trace_line.set_3d_properties(ee_path[: i + 1, 2])
        return link_line, trace_line

    anim = FuncAnimation(fig, update, frames=len(configs), interval=1000 / fps, blit=False)

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    anim.save(out_path, writer=PillowWriter(fps=fps))
    plt.close(fig)
    print(f"  saved {out_path}  ({len(configs)} frames)")
