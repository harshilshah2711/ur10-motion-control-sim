"""Piecewise-quintic trajectory through a sequence of joint-space waypoints.

Each segment between two waypoints is a per-joint quintic polynomial with
prescribed boundary position, velocity and acceleration, guaranteeing continuity
of position, velocity and acceleration at the waypoints. Waypoint velocities may
be supplied (e.g. to keep a joint moving through an intermediate waypoint);
accelerations default to zero.
"""

import numpy as np

from .quintic_coeffs import quintic_coeffs


class QuinticTrajectory:
    """Piecewise-quintic trajectory through a sequence of joint-space waypoints."""

    def __init__(self, waypoints, times, velocities=None, accelerations=None):
        self.waypoints = np.asarray(waypoints, float)  # (n_wp, n_joints)
        self.times = np.asarray(times, float)          # (n_wp,)
        n_wp, n_joints = self.waypoints.shape
        if self.times.shape != (n_wp,):
            raise ValueError("times must have one entry per waypoint")
        if np.any(np.diff(self.times) <= 0):
            raise ValueError("times must be strictly increasing")

        self.velocities = (
            np.zeros_like(self.waypoints) if velocities is None else np.asarray(velocities, float)
        )
        self.accelerations = (
            np.zeros_like(self.waypoints) if accelerations is None else np.asarray(accelerations, float)
        )

        # Pre-compute the quintic coefficients for each segment.
        self._segments = []
        for k in range(n_wp - 1):
            T = self.times[k + 1] - self.times[k]
            coeffs = quintic_coeffs(
                self.waypoints[k], self.waypoints[k + 1],
                self.velocities[k], self.velocities[k + 1],
                self.accelerations[k], self.accelerations[k + 1],
                T,
            )
            self._segments.append(coeffs)  # (n_joints, 6)

    @property
    def duration(self):
        return self.times[-1] - self.times[0]

    def sample(self, t):
        """Position, velocity and acceleration (each n_joints,) at absolute time t."""
        t = np.clip(t, self.times[0], self.times[-1])
        k = int(np.searchsorted(self.times, t, side="right") - 1)
        k = min(max(k, 0), len(self._segments) - 1)
        tau = t - self.times[k]
        c = self._segments[k]  # (n_joints, 6)
        powers = np.array([tau ** i for i in range(6)])
        dpowers = np.array([0, 1, 2 * tau, 3 * tau ** 2, 4 * tau ** 3, 5 * tau ** 4])
        ddpowers = np.array([0, 0, 2, 6 * tau, 12 * tau ** 2, 20 * tau ** 3])
        return c @ powers, c @ dpowers, c @ ddpowers

    def sample_grid(self, dt=0.01):
        """Uniformly sample the whole trajectory. Returns (t, q, qd, qdd) arrays."""
        t = np.arange(self.times[0], self.times[-1] + dt, dt)
        q = np.zeros((len(t), self.waypoints.shape[1]))
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
        for i, ti in enumerate(t):
            q[i], qd[i], qdd[i] = self.sample(ti)
        return t, q, qd, qdd
