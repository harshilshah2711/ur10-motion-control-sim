# UR10 Motion Control: Kinematics and Trajectory Simulation

![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-scientific%20computing-013243?logo=numpy&logoColor=white)
![SciPy](https://img.shields.io/badge/SciPy-rotations-8CAAE6?logo=scipy&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-plots%20and%20animation-11557C)
![License](https://img.shields.io/badge/License-MIT-green)

A small Python simulation of motion control for a 6-DOF Universal Robots UR10 arm.
The forward and inverse kinematics and the quintic trajectory generator are all
written from scratch with NumPy, with no robotics toolbox or physics engine doing
the work behind the scenes, so you can read exactly how each step works. It runs
after a single `pip install`.

<p align="center">
  <img src="results/ptp_animation.gif" width="380" alt="UR10 point-to-point motion">
  <img src="results/waypoints_animation.gif" width="380" alt="UR10 motion through waypoints">
</p>
<p align="center"><em>Left: the point-to-point sequence (home, target, final), stopping fully at each configuration. Right: the same waypoints, but sweeping through the middle one without stopping.</em></p>

You give it a Cartesian target pose. It solves for a joint configuration with
numerical inverse kinematics, then builds quintic trajectories that carry the arm
through the waypoints home, IK target, final, while keeping position, velocity and
acceleration continuous. There are two motions to look at.

**1. Point-to-point sequence.** Every waypoint has zero velocity, so the arm comes
to a full stop at each configuration before moving on, like a run of separate
point-to-point moves. Every joint velocity passes through zero at the middle
waypoint (t = 2.5 s).

<p align="center">
  <img src="results/ptp_motion.png" width="640" alt="Point-to-point sequence joint states and velocities">
</p>

**2. Motion through the waypoints.** Joints 1 and 4 get a non-zero velocity at the
middle waypoint, so they pass straight through it instead of stopping (the rest
still stop). That gives a smoother, quicker path when the arm doesn't need to pause.

<p align="center">
  <img src="results/waypoints_motion.png" width="640" alt="Motion sweeping through the middle waypoint">
</p>

## What it does

- Forward kinematics from the UR10 Denavit-Hartenberg parameters.
- Geometric Jacobian built from the link frames.
- Inverse kinematics with a damped-least-squares (Levenberg-Marquardt) iteration on
  the 6-D pose error (position plus axis-angle orientation). It stays stable near
  singularities and reaches sub-micrometre pose error in a few dozen iterations for
  the demo target.
- Quintic (5th-order) polynomial trajectories through any set of joint-space
  waypoints, with optional waypoint velocities (so a joint can pass through a
  waypoint instead of stopping) and zero velocity and acceleration at the ends.
- 3D animations of the arm, plus joint position and velocity plots for each motion.

## How it works

**Inverse kinematics.** Each iteration builds the pose error `e = [Δp; Δθ]` from the
position difference and the axis-angle vector of `R_target · R_currentᵀ`, then takes
the damped-least-squares step

```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
```

This is the Levenberg-Marquardt form of the pose update. The damping λ keeps the
step under control through wrist singularities.

**Quintic trajectory.** For each segment it solves the six coefficients of
`q(t) = Σ cₖ tᵏ` from the position, velocity and acceleration at both ends, which
gives motion that stays continuous up to acceleration. With zero velocity and
acceleration at the ends, this is the usual `10τ³ - 15τ⁴ + 6τ⁵` curve.

## Repository layout

Each file holds a single function, the way MATLAB does it, grouped into packages:

```
ur10_sim/
  robot.py                          UR10 DH parameters and joint names
  config.py                         demo constants (home, final, target, timing)
  kinematics/
    dh_transform.py                 one DH homogeneous transform
    link_frames.py                  cumulative frames from base to flange
    forward_kinematics.py           flange pose
    geometric_jacobian.py           6x6 geometric Jacobian
    pose_error.py                   6-D pose-error twist
    make_pose.py                    pose from a translation and Euler angles
    inverse_kinematics.py           damped-least-squares IK
  trajectory/
    quintic_coeffs.py               quintic coefficients for one segment
    quintic_trajectory.py           QuinticTrajectory (piecewise)
  motion/
    solve_target.py                 IK for the demo target
    waypoint_trajectory.py          build the home to target to final trajectory
  viz/
    arm_points.py                   link-frame origins for plotting
    plot_states_velocities.py       joint state and velocity figure
    make_animation.py               3D animation
simulate.py                         run IK and the trajectories, save the figures
visualize.py                        render the animation GIFs
results/                            generated figures and animations
```

## Running it

```bash
pip install -r requirements.txt
python simulate.py     # writes results/ptp_motion.png and waypoints_motion.png
python visualize.py    # writes results/ptp_animation.gif and waypoints_animation.gif
```

Or call it directly:

```python
import numpy as np
from ur10_sim import make_pose, inverse_kinematics, forward_kinematics

target = make_pose([0.6, 0.0, 1.0], [np.pi/4, np.pi/4, -np.pi/4])
q, info = inverse_kinematics(target, q0=np.zeros(6))
print(info["converged"], info["iterations"])
print(np.round(forward_kinematics(q)[:3, 3], 4))   # position it reached
```

## Background

I first did this as a Modelling and Control of Robotic Manipulators project at TU
Dortmund, where the same UR10 IK and trajectory motion ran through ROS on a real
arm, over the topic interface and a `FollowJointTrajectory` action client. This repo
redoes those ideas as a standalone simulation with as few dependencies as I could
manage.

The two plots above line up with the joint-state and joint-velocity results from
that project: the point-to-point sequence (zero waypoint velocity, stop at each) and
the motion that passes through the middle waypoint.

> A note on topic vs. action-client execution: in the original ROS project the same
> trajectory went out three ways, over a topic publisher, a blocking action client,
> and a non-blocking action client with feedback callbacks. Those only differ in how
> ROS moves the message around; the commanded joint motion, and so the plots, come
> out identical. A kinematic simulation has no network layer, so I show that motion
> once instead of three times under different labels.

A natural next step would be to feed the trajectories to a physics simulator like
PyBullet, or publish them over ROS 2 to drive a real UR10.

## License

MIT, see [LICENSE](LICENSE).
