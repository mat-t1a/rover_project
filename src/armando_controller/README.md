# armando_controller

🤖 **Torque control of the arm Armando (4 DoF), the only controller of joints 1–4:** a
**`FollowJointTrajectory` action server** for the timed trajectories (q, qd, qdd) planned by
MoveIt in [`rover_manipulation`](../rover_manipulation/README.md), and **joint-space feedback
linearization** (inverse dynamics control) that tracks them and holds the final configuration.

The dynamic model comes from [`armando_kdl`](../armando_kdl/README.md); the node commands
`armando_effort_controller` (`JointGroupEffortController`) of
[`rover_bringup`](../rover_bringup/README.md), whose `sim.launch.py` starts it as soon as that
controller is active.

Dependencies: `armando_kdl`, `rclcpp`, `rclcpp_action`, `control_msgs`, `trajectory_msgs`,
`sensor_msgs`, `std_msgs`, `eigen`.

---

## 🗂️ Layout

```text
armando_controller/
├── include/armando_controller/          (sources in src/, same names)
│   ├── joint_trajectory.hpp             reference: quintic Hermite interpolation between waypoints (q, qd, qdd)
│   └── kdl_control.hpp                  KDLController: joint-space feedback linearization on the armando_kdl model
├── src/armando_controller_node.cpp      ROS 2 node: action server + torques at every /joint_states (250 Hz)
├── config/armando_controller.yaml       gains, HOME, goal tolerances
└── launch/armando_controller.launch.py  the node (included by rover_bringup/sim.launch.py)
```

The library `armando_controller_lib` does not depend on ROS and is separate from the executable.

---

## 🔭 How it works

```text
FollowJointTrajectory goal (armando_joint_1..4, points with time_from_start)
      │  reordered to chain order; the current state is added as t = 0 if the first point is later
      ▼
JointTrajectory: q_d(t), qd_d(t), qdd_d(t)    (quintic per segment: continuous up to acceleration)
      │  at every /joint_states message (250 Hz)
      ▼
KDLController: τ = M(q) a + C(q, qd) qd + g(q) + D qd
      │  τ saturated at the URDF effort limits (5 N·m)
      ▼
/armando_effort_controller/commands        + action result when q reaches q_goal
```

| Situation | Behaviour |
|---|---|
| Start | from the measured configuration to `home.positions` in `home.duration` s |
| No active goal (after cancel or abort) | hold the current reference |
| New goal | preempts the active one, which ends aborted with "preempted by a new trajectory" |
| Success | after the trajectory duration, \|q_goal − q\| ≤ `goal.position_tolerance` on every joint and \|qd\| ≤ `goal.velocity_tolerance` |
| Failure | conditions not met within `goal.time_tolerance`: `GOAL_TOLERANCE_VIOLATED` |

---

## 🧮 Control law

📐 Joint-space feedback linearization (Siciliano 6.4.2–6.4.3):

```text
τ = M(q) a + C(q, qd) qd + g(q) + D qd
a = qdd_d + Kd (qd_d − qd) + Kp (q_d − q) + Ki ∫(q_d − q) dt
```

With an exact model qdd = a, so the error follows ë + Kd ė + Kp e = 0, with Kp = ω_n², Kd = 2ζω_n,
ω_n = 20 rad/s, ζ = 1: the arm follows exactly the joint path MoveIt checked as collision-free.

💡 **Why an integral term** (`joint.ki: 0.0` gives a pure PD): an unmodelled torque sees the
stiffness M(q)·Kp, very small on the wrist (tiny inertia). With PD only, joint 4 stayed
0.017–0.022 rad from the goal in Gazebo, beyond the 0.01 rad tolerance, and executions were
aborted. s³ + Kd s² + Kp s + Ki is stable for Ki < Kd·Kp = 16000; Ki = 2000 puts the integral zero
at 5 rad/s. The integral is clamped at ±`joint.integral_limit` (anti-windup).

📝 **Model notes:** the URDF rpy of Armando use exact π/2 and π, so joints 2–4 are exactly
parallel; with ω_n = 20 the wrist steady-state error stays below 0.01 rad (about 0.04 rad with
ω_n = 10).

---

## ⚙️ Parameters (`config/armando_controller.yaml`)

| Key | Value | Meaning |
|---|---|---|
| `base_link`, `tip_link` | `armando_base_link`, `armando_tcp_link` | KDL chain |
| `gravity` | `[0, 0, -9.81]` | gravity in `base_link` (rover on flat ground) |
| `joint.kp`, `joint.kd` | 400, 40 | ω_n = 20 rad/s, ζ = 1 |
| `joint.ki`, `joint.integral_limit` | 2000, 0.01 rad·s | integral action and its clamp |
| `home.positions` | `[-1.5708, -0.391, 0.992, 1.85]` rad | SRDF state `home`: arm turned to the rear, camera looking at the ground behind the rover |
| `home.duration` | 5.0 s | duration of the HOME motion (largest motion 1.85 rad, velocity limit 1 rad/s) |
| `goal.position_tolerance`, `goal.velocity_tolerance`, `goal.time_tolerance` | 0.01 rad, 0.05 rad/s, 1.0 s | goal tolerances |

---

## 📡 Interfaces

| Interface | Type | Direction |
|---|---|---|
| `/robot_description` | `std_msgs/String` (transient local) | subscribed |
| `/joint_states` | `sensor_msgs/JointState` | subscribed |
| `/armando_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | action server |
| `/armando_effort_controller/commands` | `std_msgs/Float64MultiArray` | published |

---

## 🚀 Launch: armando_controller.launch.py

Normally started by `rover_bringup/sim.launch.py`; alone, on a running simulation:

```bash
ros2 launch armando_controller armando_controller.launch.py
```

| Argument | Default | Meaning |
|---|---|---|
| `controller_params_file` | `config/armando_controller.yaml` | parameters of the node |
| `use_sim_time` | `true` | use `/clock` |

It is not called `params_file` because launch configurations are shared between included launch
files: the `params_file` of Nav2 or explore_lite, launched with the simulation, would replace it.

✋ A trajectory by hand, without MoveIt:

```bash
ros2 action send_goal /armando_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [armando_joint_1, armando_joint_2, armando_joint_3, armando_joint_4],
    points: [{positions: [0.5, 0.4, 0.5, 0.2], time_from_start: {sec: 3}}]}}"
```
