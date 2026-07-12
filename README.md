# UR10 Motion Control — Kinematics & Trajectory Simulation

![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-scientific%20computing-013243?logo=numpy&logoColor=white)
![SciPy](https://img.shields.io/badge/SciPy-rotations-8CAAE6?logo=scipy&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-plots%20%26%20animation-11557C)
![License](https://img.shields.io/badge/License-MIT-green)

A self-contained Python simulation of pick-and-place style motion control for a
6-DOF **Universal Robots UR10** manipulator. The forward/inverse kinematics and
the quintic trajectory generator are implemented **from scratch with NumPy** — no
robotics toolbox or physics engine — so the maths is fully visible and the whole
thing runs from a single `pip install`.

<p align="center">
  <img src="results/ptp_animation.gif" width="380" alt="UR10 point-to-point motion">
  <img src="results/waypoints_animation.gif" width="380" alt="UR10 motion through waypoints">
</p>
<p align="center"><em>Left: point-to-point sequence — home → target → final, stopping fully at each. &nbsp; Right: through waypoints — joints sweep through the intermediate waypoint without stopping.</em></p>

Given a Cartesian target pose, the solver finds a joint configuration with
numerical inverse kinematics, then piecewise-quintic trajectories carry the arm
through the waypoints home → IK target → final with continuous position, velocity
and acceleration. Two motion experiments are reproduced.

**1 — Point-to-point sequence.** Zero velocity at every waypoint, so the arm comes
to a full stop at each configuration — a series of discrete point-to-point moves.
Every joint velocity crosses zero at the intermediate waypoint (t = 2.5 s).

<p align="center">
  <img src="results/ptp_motion.png" width="640" alt="Point-to-point sequence joint states and velocities">
</p>

**2 — Motion through waypoints.** Joints 1 and 4 are given a non-zero velocity at
the intermediate waypoint, so they sweep *through* it without stopping (the others
still stop) — a smoother, faster path when the arm needn't halt mid-way.

<p align="center">
  <img src="results/waypoints_motion.png" width="640" alt="Motion sweeping through the intermediate waypoint">
</p>

## What it does

- **Forward kinematics** from the UR10 Denavit–Hartenberg parameters.
- **Geometric Jacobian** assembled analytically from the link frames.
- **Inverse kinematics** via a **damped-least-squares / Levenberg–Marquardt**
  iteration on the 6-D pose error (position + axis-angle orientation), robust
  near singularities. Converges to sub-µm pose error in a few dozen iterations
  for the demo target.
- **Quintic (5th-order) polynomial trajectories** through arbitrary joint-space
  waypoints, with prescribed waypoint velocities (so a joint can pass *through* an
  intermediate waypoint instead of stopping) and zero start/end velocity and
  acceleration.
- **3D animation** of the arm plus joint position/velocity plots for each motion.

## Method notes

**Inverse kinematics.** At each iteration the pose error `e = [Δp; Δθ]` is formed
from the translation difference and the axis-angle vector of `R_target · R_currentᵀ`.
The joint update is the damped-least-squares step

```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
```

which is the Levenberg–Marquardt form for the pose objective; the damping `λ`
keeps the step bounded through wrist singularities.

**Quintic trajectory.** Each segment solves for the six coefficients of
`q(t) = Σ cₖ tᵏ` from the boundary position, velocity and acceleration at both
ends, giving C²-continuous motion. With zero boundary derivatives this reduces to
the familiar `10τ³ − 15τ⁴ + 6τ⁵` profile.

## Repository layout

Each source file holds a single function (MATLAB-style), grouped into packages:

```
ur10_sim/
  robot.py                          UR10 DH parameters + joint names
  config.py                         scenario constants (home/final/target/timing)
  kinematics/
    dh_transform.py                 one DH homogeneous transform
    link_frames.py                  cumulative frames base -> flange
    forward_kinematics.py           flange pose
    geometric_jacobian.py           6x6 geometric Jacobian
    pose_error.py                   6-D pose-error twist
    make_pose.py                    pose from translation + Euler angles
    inverse_kinematics.py           damped-least-squares IK
  trajectory/
    quintic_coeffs.py               quintic coefficients for one segment
    quintic_trajectory.py           QuinticTrajectory (piecewise)
  motion/
    solve_target.py                 IK for the demo target
    waypoint_trajectory.py          build the home -> target -> final trajectory
  viz/
    arm_points.py                   link-frame origins for plotting
    plot_states_velocities.py       joint state/velocity figure
    make_animation.py               3D animation
simulate.py                         run IK + trajectories, save the figures
visualize.py                        render the animation GIFs
results/                            generated figures and animations
```

## Run it

```bash
pip install -r requirements.txt
python simulate.py     # -> results/ptp_motion.png, waypoints_motion.png
python visualize.py    # -> results/ptp_animation.gif, waypoints_animation.gif
```

Use the library directly:

```python
import numpy as np
from ur10_sim import make_pose, inverse_kinematics, forward_kinematics

target = make_pose([0.6, 0.0, 1.0], [np.pi/4, np.pi/4, -np.pi/4])
q, info = inverse_kinematics(target, q0=np.zeros(6))
print(info["converged"], info["iterations"])
print(np.round(forward_kinematics(q)[:3, 3], 4))   # reached position
```

## Background

This is a from-scratch Python re-implementation of the ideas from a *Modelling &
Control of Robotic Manipulators* project at TU Dortmund, where the same UR10
IK + trajectory motion was driven through ROS on real hardware (topic interface
and `FollowJointTrajectory` action client). This repository reworks the concepts
as a standalone, dependency-light kinematic simulation.

The two figures above correspond to the joint-state / joint-velocity results from
that study: a point-to-point sequence (zero waypoint velocity, stop at each) and
motion through the waypoints with a prescribed velocity at the intermediate one.

> **On blocking vs. non-blocking / topic vs. action-client execution:** in the
> original ROS study the same commanded trajectory was sent three ways — a topic
> publisher, a *blocking* action client, and a *non-blocking* action client with
> feedback callbacks. Those differ only in the ROS communication mechanism; the
> commanded joint motion (and therefore the position/velocity plots) is identical.
> A kinematic simulation has no network layer to model, so that motion is shown
> once rather than duplicated under three labels.

A natural extension is to swap the kinematic playback for a physics simulator
(e.g. PyBullet) or to publish the trajectory over ROS 2 to drive a real UR10.

## License

MIT — see [LICENSE](LICENSE).
