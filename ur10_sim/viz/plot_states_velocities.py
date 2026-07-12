"""Save a joint-position and joint-velocity figure for a trajectory."""

import os

import matplotlib

matplotlib.use("Agg")  # headless-safe backend
import matplotlib.pyplot as plt
import numpy as np

COLORS = plt.cm.viridis(np.linspace(0, 0.9, 6))


def plot_states_velocities(traj, title, out_path, waypoint_times=None, waypoints=None,
                           waypoint_velocities=None):
    """Save a figure with joint positions on top and joint velocities below.

    `out_path` is where to write the image; the folder is created if it isn't there
    already. If waypoints are passed, they show up as small dots on the curves.
    """
    t, q, qd, _ = traj.sample_grid(dt=0.01)

    fig, (ax_q, ax_v) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    for j in range(6):
        ax_q.plot(t, q[:, j], color=COLORS[j], lw=1.8, label=f"$q_{j+1}$")
        ax_v.plot(t, qd[:, j], color=COLORS[j], lw=1.8, label=r"$\dot q_{%d}$" % (j + 1))

    # Drop a marker on each commanded waypoint, like the original figures do.
    if waypoint_times is not None:
        for k, wt in enumerate(waypoint_times):
            ax_q.plot(np.full(6, wt), waypoints[k], "ko", ms=4, zorder=5)
            if waypoint_velocities is not None:
                ax_v.plot(np.full(6, wt), waypoint_velocities[k], "ko", ms=4, zorder=5)

    ax_q.set_ylabel(r"joint position  $q$  (rad)")
    ax_q.set_title(f"Joint states for {title}")
    ax_q.legend(loc="upper right", ncol=6, fontsize=8, columnspacing=1.0)
    ax_q.grid(alpha=0.3)

    ax_v.set_ylabel(r"joint velocity  $\dot q$  (rad/s)")
    ax_v.set_xlabel(r"time  $t$  (s)")
    ax_v.set_title(f"Joint velocities for {title}")
    ax_v.legend(loc="upper right", ncol=6, fontsize=8, columnspacing=1.0)
    ax_v.grid(alpha=0.3)

    fig.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    print(f"  saved {out_path}")
