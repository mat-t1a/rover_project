# rover_manipulation

🤖 **MoveIt 2 for the arm Armando, plus two nodes: `arm_goal` turns a TCP pose and a task priority
into a collision-free arm motion; `gripper_node` attaches and detaches the samples on contact.**
MoveIt plans in joint space avoiding collisions between the arm and the rest of the rover (Fra2mo,
hitch, container) and the planning-scene objects; the trajectories are executed by the
`FollowJointTrajectory` action of [`armando_controller`](../armando_controller/README.md).
**MoveIt is the only owner of inverse kinematics, position/orientation priority and
collision-free planning: there is no hand-written IK.**

![Pick and place of Armando in Gazebo](../media/pick_sequence.jpg)

Dependencies: MoveIt 2 (`moveit_core`, `moveit_ros_planning`, `moveit_ros_planning_interface`,
`moveit_ros_move_group`, `moveit_kinematics`, `moveit_planners_ompl`,
`moveit_simple_controller_manager`, `moveit_ros_visualization`), `rclcpp`, `tf2_ros`,
`tf2_eigen`, `tf2_geometry_msgs`, `ros_gz_interfaces`, `rover_description`, `armando_controller`.

---

## 🗂️ Layout

```text
rover_manipulation/
├── config/
│   ├── kinematics.yaml                 IK solver of the two planning groups: MoveIt LMA plugin, weight per priority
│   ├── joint_limits.yaml               velocity / acceleration limits for time parameterization
│   ├── planning_pipelines_config.yaml  OMPL pipeline + request adapters
│   ├── ompl_planning.yaml              planners of the two arm groups (RRTConnect by default)
│   ├── moveit_controllers.yaml         MoveItSimpleControllerManager → armando_controller
│   └── arm_goal.yaml                   parameters of arm_goal
├── launch/
│   ├── moveit.launch.py                move_group (+ RViz MotionPlanning with start_rviz:=true)
│   └── manipulation.launch.py          moveit.launch.py + arm_goal + gripper_node
├── src/
│   ├── arm_goal_node.cpp
│   └── gripper_node.cpp                attach / detach of the samples from the gripper contact sensor
└── rviz/moveit.rviz
```

The robot model is that of [`rover_description`](../rover_description/README.md):
`urdf/robot.urdf.xacro` (same kinematics as the simulation) and `srdf/rover.srdf.xacro`.

---

## 🔭 Pipeline

```text
~/target_pose (PoseStamped, any TF frame) + task_priority (POSITION_FIRST | ORIENTATION_FIRST)
  │  TF → planning frame fra2mo_base_footprint
  ▼
arm_goal → MoveIt IK: RobotState::setFromIK with return_approximate_solution
  group of the priority: armando_arm_position_first | armando_arm_orientation_first (same chain)
  solver of the group: lma_kinematics_plugin/LMAKinematicsPlugin, seed = current configuration
  validity callback: rejects solutions in collision, outside the primary-task tolerance,
  or with an arm link closer than ik.min_self_distance to another robot link
  │  MoveGroupInterface::setJointValueTarget(solution)
  ▼
move_group: one planning request per target (OMPL RRTConnect + time-optimal parameterization)
  │
  ▼
/armando_controller/follow_joint_trajectory → feedback linearization in torque
  │
  ▼
the arm stops on the goal                                               → ~/goal_reached (Bool)
```

---

## 🧮 Task priority with the LMA plugin

Armando has 4 joints for the 6 components of a pose (the TCP yaw equals the azimuth of its
position and the closing axis stays horizontal), so a generic pose cannot be reached exactly.
MoveIt's LMA plugin (`KDL::ChainIkSolverPos_LMA`, Levenberg–Marquardt) minimizes the pose error
weighted by (1, 1, 1, w, w, w), w = `orientation_vs_position`; with
`return_approximate_solution` it returns the configuration where the solver stops even with a
non-zero error. MoveIt binds the IK solver and its parameters to a planning group, so the SRDF
has two groups on the same chain and `kinematics.yaml` gives each its weight:

| `task_priority` | Group | `orientation_vs_position` | Effect |
|---|---|---|---|
| `POSITION_FIRST` | `armando_arm_position_first` | 0.003 | 1 rad of orientation error weighs like 3 mm of position: the position is reached, the orientation is the best the remaining freedom allows |
| `ORIENTATION_FIRST` | `armando_arm_orientation_first` | 5.0 | 1 rad weighs like 5 m: the orientation is reached as far as possible, the position is the closest compatible point |

✅ **The validity callback** adds the checks the approximate mode does not make:

| Check | Detail |
|---|---|
| Primary-task tolerance | approximate mode accepts any solution, even far from the target (e.g. from a random seed after a rejection): rejected if the TCP position error exceeds `position_first.position_tolerance` (2 mm) with `POSITION_FIRST`, or the orientation error exceeds `orientation_first.orientation_tolerance` (0.02 rad) with `ORIENTATION_FIRST` |
| Upside-down TCP (`POSITION_FIRST`) | Levenberg–Marquardt stays on the branch of its seed; if the start orientation is opposite to the requested one the small weight cannot switch branch, so solutions with orientation error above `position_first.max_orientation_error` (1.57 rad) are rejected and the plugin restarts from random seeds |
| Minimum distance from the rest of the robot | MoveIt's collision check is yes/no and `default_robot_padding` does not apply to self-collisions in Humble: solutions with an arm link closer than `ik.min_self_distance` (5 mm) to another robot link are rejected (`CollisionEnv::distanceSelf`; SRDF-disabled pairs ignored). Verified in Gazebo: above a sample 0.17–0.19 m from Armando's base, the elbow folded the other way (`armando_joint_3` < 0) is valid only by 0–3.2 mm and from there no collision-free path exists, neither to the grasp nor back to HOME; the other branch stays at 6.9 mm for every pick and deposit pose, HOME at 6.1 mm |
| Retries | after a rejection the plugin restarts from random seeds until `kinematics_solver_timeout` (0.3 s); if nothing is accepted the node publishes `false` |

`MoveGroupInterface::setApproximateJointValueTarget` makes the same call without a validity
callback: that is why `arm_goal` calls `setFromIK` on a state of the `PlanningSceneMonitor` and
passes the solution as a joint target.

⚠️ **Limitation (local minimum):** Levenberg–Marquardt finds the local minimum nearest to the
seed; with `POSITION_FIRST` the orientation is the best of that branch, not the global best.

---

## 🧠 Node arm_goal

**One planning request per target** (`planning.attempts` parallel OMPL attempts inside it): the
arm moves at most once per target, and a failed plan or execution is reported on `goal_reached`
and not retried. The node logs the TCP error of the IK solution and, after execution, the
residual error from the current state. It adds a `ground` box to the planning scene, its top face
just below z = 0 of `fra2mo_base_footprint`.

| Interface | Type | Direction |
|---|---|---|
| `/arm_goal/target_pose` | `geometry_msgs/PoseStamped` (any TF frame) | subscribed |
| `/arm_goal/named_target` | `std_msgs/String` (SRDF state, e.g. `home`, `marker_view`) | subscribed |
| `/arm_goal/goal_reached` | `std_msgs/Bool` (transient local) | published |
| `move_action`, `execute_trajectory` | MoveGroupInterface → move_group | action client |

⚙️ **Parameters** (`config/arm_goal.yaml`):

| Key | Value | Meaning |
|---|---|---|
| `task_priority` | `POSITION_FIRST` | `POSITION_FIRST` or `ORIENTATION_FIRST`, settable at runtime |
| `position_first.position_tolerance` | 0.002 m | largest TCP position error accepted with `POSITION_FIRST` |
| `position_first.max_orientation_error` | 1.57 rad | rejects the upside-down solutions with `POSITION_FIRST` |
| `orientation_first.orientation_tolerance` | 0.02 rad | largest orientation error accepted with `ORIENTATION_FIRST` |
| `ik.min_self_distance` | 0.005 m | smallest distance of an arm link from another robot link |
| `planning_groups.position_first`, `planning_groups.orientation_first` | `armando_arm_position_first`, `armando_arm_orientation_first` | SRDF groups of the two priorities |
| `end_effector_link` | `armando_tcp_link` | controlled point, between the finger tips |
| `planning.time`, `planning.attempts` | 5 s, 3 | the single planning request of a target |
| `planning.velocity_scaling`, `planning.acceleration_scaling` | 0.5, 0.5 | fractions of the `joint_limits.yaml` limits |
| `ground.height`, `ground.size` | −0.002 m, 4 m | ground box in the planning scene |

---

## 🧠 Node gripper_node

The gripper is position-commanded only, on `/armando_gripper_controller/commands`
(`std_msgs/Float64MultiArray`); the mission uses 0.78 = open, 0.7 = HOME, −0.08 = closed on a
sample. `gripper_node` watches those commands and the palm/finger contact sensor: **closing**
(command ≤ `close_threshold`, 0.0) with a `sample_*` model in contact → publishes
`/armando/gripper/<model>/attach` (DetachableJoint); **opening** (command ≥ `open_threshold`,
0.5) → publishes `detach` for the attached model. The grasp is made rigid by the DetachableJoint,
not by friction; the gripper has no trajectory controller (it receives the final position
directly).

| Interface | Type | Direction |
|---|---|---|
| `/armando_gripper_controller/commands` | `std_msgs/Float64MultiArray` | subscribed |
| `/armando/gripper/contact` | `ros_gz_interfaces/Contacts` | subscribed |
| `/armando/gripper/<model>/attach`, `/detach` | `std_msgs/Empty` | published |
| `/gripper/attached` | `std_msgs/String` (transient local): attached model, empty if none | published |

---

## ⚙️ Configuration files

| File | Content |
|---|---|
| `kinematics.yaml` | both arm groups: `lma_kinematics_plugin/LMAKinematicsPlugin`, `kinematics_solver_timeout` 0.3 s, `orientation_vs_position` 0.003 / 5.0 |
| `joint_limits.yaml` | `max_velocity` 1.0 rad/s and `max_acceleration` 2.0 rad/s² per joint; default scaling factors |
| `ompl_planning.yaml` | planner configurations; `RRTConnect` is the default for both groups |
| `planning_pipelines_config.yaml` | OMPL pipeline; request adapters: time-optimal parameterization and start-state fixes |
| `moveit_controllers.yaml` | `armando_controller` as the `FollowJointTrajectory` controller of `armando_joint_1..4`; `moveit_manage_controllers: false` |

⏱️ **Execution margins:** `trajectory_execution.allowed_goal_duration_margin` (2 s) is larger than
`armando_controller`'s `goal.time_tolerance` (1 s), so the controller decides the result before
MoveIt's timeout; `allowed_start_tolerance` is 0.01 rad.

---

## 🚀 Launch files and usage

| Launch | Arguments (default) | Starts |
|---|---|---|
| `moveit.launch.py` | `start_rviz` (`false`), `use_sim_time` (`true`) | `move_group` (+ RViz MotionPlanning) |
| `manipulation.launch.py` | `start_rviz` (`false`), `use_sim_time` (`true`) | `moveit.launch.py` + `arm_goal` + `gripper_node` |

```bash
ros2 launch rover_bringup sim.launch.py                       # shell 1: simulation (+ armando_controller)
ros2 launch rover_manipulation manipulation.launch.py         # shell 2 (start_rviz:=true for MotionPlanning)

ros2 param set /arm_goal task_priority ORIENTATION_FIRST      # optional; default POSITION_FIRST
ros2 topic pub --once /arm_goal/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: fra2mo_base_footprint}, pose: {position: {x: -0.41, y: 0.04, z: 0.20}, orientation: {x: 0.5019, y: 0.8649, z: 0.0, w: 0.0}}}"
ros2 topic echo /arm_goal/goal_reached
ros2 topic pub --once /arm_goal/named_target std_msgs/msg/String "{data: home}"
```

The target can be in any TF frame (e.g. `fra2mo_base_footprint` or a marker frame); `arm_goal`
transforms it to `fra2mo_base_footprint`, where z = 0 is the ground. The mission's pick and place
is `armando_pick_place` in [`rover_mission`](../rover_mission/README.md), which drives the arm
through `/arm_goal/*` and the gripper through `/armando_gripper_controller/commands`.
