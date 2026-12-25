# Cartesian impedance control in ROS 2

[![build and test](https://github.com/heykel95-lab/ros2-cartesian-impedance/actions/workflows/ci.yml/badge.svg)](https://github.com/heykel95-lab/ros2-cartesian-impedance/actions/workflows/ci.yml)

A small ROS 2 (Jazzy) package in C++: an impedance controller moves a **simulated** 7-axis arm
with Franka kinematics onto a surface and holds a compliant contact. No robot is needed.

It takes up ideas from the master's thesis
[Thesis_Final_Control](https://github.com/heykel95-lab/Thesis_Final_Control), which ran on a real
Franka Research 3 with libfranka. This package is separate code and has not been run on a real robot.

## How it works

```text
target_pose ──> controller_node ── joint_torques ──> simulation_node ──> contact_wrench
                     ^     └──> ee_pose                     │
                     └──────────── joint_states ────────────┘   (1 kHz)
```

- **Impedance:** `τ = Jᵀ (K e − D ẋ) − N d q̇`, with position and orientation error `e`
- **Damping:** `D = 2 ζ √(m K)` per task axis, from the operational-space inertia
- **Null space:** `N` comes from an SVD of the Jacobian, so damping the redundant joint motion
  produces no static force at the flange

## Run

```bash
mkdir -p ws/src && cd ws/src
git clone https://github.com/heykel95-lab/ros2-cartesian-impedance.git
cd .. && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch cartesian_impedance demo.launch.py
```

In a second terminal, set a target 30 mm below the surface and watch the force settle near 11 N:

```bash
source install/setup.bash
ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
  "{pose: {position: {x: 0.307, y: 0.0, z: 0.54}, orientation: {x: 0.924, y: -0.383, z: 0.0, w: 0.0}}}"
ros2 topic echo /contact_wrench --field wrench.force.z
```

## Tests

`colcon test` checks the Jacobian against finite differences, that null-space torques produce no
wrench, convergence in free space, and that null-space damping reduces null-space motion. A launch
test runs both nodes and compares the contact force with the two springs in series:
`F = 0.03 m · 400 · 5000 / (400 + 5000) N/m = 11.1 N`.

## Limits

The simulation uses a constant diagonal joint inertia, assumes compensated gravity and Coriolis
torques, and has no friction or torque limits. The nodes exchange data over normal topics without
real-time guarantees, so this is not a driver for a real robot.
