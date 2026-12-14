# Rover workspace: how the project works

🤖 **The colcon workspace of the project: robot, mission, architecture, packages, launch commands
and configuration.** Image and container are covered in the [repository README](../README.md);
every command below runs inside the container, in `/root/ros2_ws`, with the workspace sourced.

---

## 🤖 The robot

One robot, one URDF, one TF tree: the three parts move together. Fra2mo and Armando are the
robots of the Robotics Lab class, reused here (see [`rover_description`](rover_description/README.md)).

| Part | Hardware (simulated) | Role |
|---|---|---|
| **Fra2mo** | differential-drive base, 2D LiDAR (±176.25°, 7.5° blind sector at the rear), RealSense D435 RGB-D (424×240 at 10 Hz) | localization, navigation, exploration, long-range sample detection |
| **Container** | passive trailer on a rigid tow hitch, caster wheel, 4 compartments (about 13×8.5 cm), ArUco markers 23–26 (2.8 cm) | deposit targets |
| **Armando** | 4-DoF arm mounted on the container: torque-controlled joints, position-controlled gripper with mimic fingers and a contact sensor, eye-in-hand camera (1024×768 at 15 Hz) | sample confirmation, marker reading, pick and place |

The world `mars_full` is a closed 14×14 m arena (x ∈ [−8.2, 5.8] m, y ∈ [−5.8, 8.2] m, rover
spawned at the origin) with rocks, boulders, an open ring, two walls and 9 samples: 3 cm cubes,
two per colour (red, green, blue, yellow) plus a green one inside the ring. Colour → compartment
marker: red 23, green 24, blue 25, yellow 26.

![The world mars_full in Gazebo, with the rover at its spawn pose](media/gazebo_world.jpg)

---

## 🎯 The mission

`ros2 launch rover_mission mission.launch.py` starts everything. One cycle per sample, repeated
forever:

1. **Explore:** frontier exploration with explore_lite on the live map (SLAM mode, default), or
   one waypoint patrol on the saved map (AMCL mode).
2. **Wait for a sample:** `sample_registry` merges the detections of both cameras and publishes a
   sample once it has been seen 5 times.
3. **Pause the exploration** (localization and TF keep running).
4. **Approach:** choose a collision-free pose 0.75 m from the sample with the container rear
   facing it; drive there with Nav2; turn on the spot until Armando's camera sees the sample and
   centre it in closed loop; back up until it is 0.18–0.21 m from Armando's base.
5. **Pick and place:** Fra2mo stands still and sends a `PickPlaceSample` goal; Armando confirms
   the sample with its camera, reads the ArUco marker of the colour, picks the sample, deposits it
   in the compartment, returns to HOME and answers.
6. **Resume** the exploration.

🛡️ **Safety: the two robots never move at the same time.**

| Rule | Check |
|---|---|
| Fra2mo moves only when the arm is in HOME | service `ArmAtHome`, every arm joint within 0.05 rad of the SRDF `home` |
| Armando leaves HOME only when Fra2mo stands still | service `BaseStopped`, odometry below 0.01 m/s and 0.02 rad/s |
| One pick at a time | Armando's action server rejects goals while busy, and rejects cancel requests |

⚠️ **Errors:** every phase of Armando has a timeout. On any failure after leaving HOME, Armando
releases a held sample at its grasp point, returns gripper and arm to HOME and answers
`success = false`; the sample stays `DETECTED` and is retried after the others. Only a sample with
no feasible approach pose becomes `NOT_EXTRACTED`, for 300 s. Full flow, Behavior Tree and
thresholds: [`rover_mission`](rover_mission/README.md).

---

## 🏗️ Architecture

```text
                       Gazebo Harmonic  (world mars_full, physics 1 kHz)
                                │ ros_gz_bridge · gz_ros2_control (1 kHz)
      ┌─────────────────────────┼──────────────────────────────────────┐
      ▼                         ▼                                      ▼
 rover_localization      rover_perception                      rover_manipulation
 slam_toolbox  OR        sample detectors (Armando, D435)      MoveIt 2 move_group
 map_server + AMCL       aruco_ros marker_publisher            arm_goal (LMA IK + OMPL)
 /map, TF map→odom       Detection3D, MarkerArray              gripper (DetachableJoint)
      │                         │                                      │ FollowJointTrajectory
      ▼                         ▼                                      ▼
 rover_navigation        rover_mission                         armando_controller
 Nav2 + collision_monitor  sample_registry ── fra2mo_mission   joint-space feedback
 → /fra2mo/cmd_vel         (Behavior Tree) ── armando_pick_place   linearization → torques
      ▲                                │ PickPlaceSample, ArmAtHome, BaseStopped
 rover_exploration                     │
 explore_lite (SLAM only)
```

🚗 **Base velocity chain** (single publisher on `/fra2mo/cmd_vel`) and 🦾 **arm chain**:

```text
controller_server (DWB) → cmd_vel_nav → velocity_smoother → /cmd_vel → collision_monitor → /fra2mo/cmd_vel
behavior_server (Spin, BackUp, DriveOnHeading) ───────────→ /cmd_vel
fra2mo_mission (closed-loop spin) ─────────────────────────→ /cmd_vel

TCP pose + priority → arm_goal → MoveIt IK (LMA plugin, approximate) → OMPL plan + time parameterization
  → /armando_controller/follow_joint_trajectory → feedback linearization (KDL model) → joint torques
```

---

## 📦 Packages

Each package README describes its nodes, topics, services, actions, launch arguments and
configuration files.

| Package | Type | Responsibility | Main executables / launch files |
|---|---|---|---|
| [`rover_description`](rover_description/README.md) | data | URDF/xacro, meshes, sensors, `ros2_control` interfaces, SRDF for MoveIt, RViz config | `rviz.launch.py` |
| [`rover_bringup`](rover_bringup/README.md) | data | Gazebo world and models, controllers, ROS–Gazebo bridge, DetachableJoints, simulation start-up | `sim.launch.py` |
| [`armando_kdl`](armando_kdl/README.md) | C++ library | KDL chain and joint-space dynamic model of Armando | library `armando_kdl::armando_kdl` |
| [`armando_controller`](armando_controller/README.md) | C++ | FollowJointTrajectory server, feedback linearization in torque | `armando_controller_node`, `armando_controller.launch.py` |
| [`rover_manipulation`](rover_manipulation/README.md) | C++ | MoveIt 2 config, arm goals with task priority, gripper attach/detach | `move_group`, `arm_goal`, `gripper_node`, `manipulation.launch.py` |
| [`rover_perception`](rover_perception/README.md) | Python | coloured-sample detector (both cameras), ArUco launch | `sample_detector_node`, `samples.launch.py`, `aruco.launch.py` |
| [`rover_localization`](rover_localization/README.md) | data | slam_toolbox **or** AMCL + map_server, saved map | `slam.launch.py`, `amcl.launch.py` |
| [`rover_navigation`](rover_navigation/README.md) | data | official Nav2 servers and collision_monitor | `navigation.launch.py` |
| [`rover_exploration`](rover_exploration/README.md) | Python + data | wait for Nav2, initial spin and drive, explore_lite | `explore.launch.py` |
| [`rover_interfaces`](rover_interfaces/README.md) | interfaces | `PickPlaceSample` action, `ArmAtHome`, `BaseStopped`, `SetSampleStatus`, `Sample` | – |
| [`rover_mission`](rover_mission/README.md) | Python | the whole mission: Behavior Tree, pick-and-place server, sample registry | `mission.launch.py` |
| `m-explore-ros2` | third party | frontier exploration (`explore_lite`), unmodified | `explore` |

---

## 🚀 Running the project

### 🛰️ Full mission

```bash
ros2 launch rover_mission mission.launch.py                       # SLAM + explore_lite (default)
ros2 launch rover_mission mission.launch.py localization:=amcl    # AMCL on the saved map + waypoint patrol
ros2 launch rover_mission mission.launch.py gui:=false rviz:=false   # headless
```

| Argument | Default | Meaning |
|---|---|---|
| `localization` | `slam` | `slam`: slam_toolbox + explore_lite; `amcl`: AMCL on `map` + patrol of `patrol.waypoints` |
| `map` | `rover_localization/maps/mars_full.yaml` | saved map (AMCL only) |
| `mission_params_file` | `rover_mission/config/mission.yaml` | parameters of the three mission nodes, e.g. waypoints of another map |
| `gui`, `rviz` | `true` | Gazebo GUI and RViz |

Watch it from a second shell:

```bash
ros2 topic echo /sample_registry/samples                                      # samples and their status
ros2 topic echo /armando_pick_place/pick_place_sample/_action/feedback        # phase of Armando
```

### 🧩 Single subsystems

Each package also runs on its own: simulation first, then each piece in its own shell.

```bash
ros2 launch rover_bringup sim.launch.py                                  # simulation only
ros2 launch rover_description rviz.launch.py                             # robot model only, no simulator
ros2 launch rover_localization slam.launch.py                            # live map (or amcl.launch.py)
ros2 launch rover_navigation navigation.launch.py                        # Nav2
ros2 launch rover_exploration explore.launch.py                          # exploration (SLAM only)
ros2 launch rover_perception samples.launch.py camera:=fra2mo            # sample detector (or camera:=armando)
ros2 launch rover_perception aruco.launch.py                             # ArUco markers
ros2 launch rover_manipulation manipulation.launch.py                    # MoveIt + arm_goal + gripper
```

```bash
# navigation goal in the map frame
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"

# arm: TCP pose in any TF frame; position has priority by default
ros2 topic pub --once /arm_goal/target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: fra2mo_base_footprint}, pose: {position: {x: -0.41, y: 0.04, z: 0.20}, orientation: {x: 0.5019, y: 0.8649, z: 0.0, w: 0.0}}}"
ros2 topic pub --once /arm_goal/named_target std_msgs/msg/String "{data: home}"

# map a new world by hand (only without Nav2), then save it
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/fra2mo/cmd_vel
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/rover_localization/maps/my_map --free 0.196 \
  --ros-args -p use_sim_time:=true
```

---

## ⚙️ Configuration files

Every parameter lives in a YAML file of the package that uses it, in SI units (m, rad, s, Hz).
Package READMEs explain the keys that matter and why; every YAML file comments its non-default
keys.

| What | File |
|---|---|
| mission: thresholds, distances, timeouts, colours → markers, AMCL waypoints | `rover_mission/config/mission.yaml` |
| controllers (1 kHz manager, diff drive, gripper, arm effort) | `rover_bringup/config/controllers/*.yaml` |
| ROS ↔ Gazebo bridge | `rover_bringup/config/bridges/rover_bridge.yaml` |
| graspable samples (DetachableJoints) | `rover_bringup/config/graspable_samples.yaml` |
| arm controller gains and HOME | `armando_controller/config/armando_controller.yaml` |
| MoveIt: IK solvers, planners, limits, controllers; arm_goal | `rover_manipulation/config/*.yaml` |
| HSV ranges and per-camera detector settings | `rover_perception/config/sample_detector.yaml` |
| slam_toolbox, AMCL + map_server, saved map | `rover_localization/config/*.yaml`, `rover_localization/maps/` |
| Nav2 and collision_monitor | `rover_navigation/config/nav2_params.yaml` |
| explore_lite | `rover_exploration/config/explore_params.yaml` |

---

## 📊 Results

Measured in Gazebo, in Docker, on two simulated missions, both stopped on purpose after the 5th
deposit. Metrics come from recordings of the two runs (TF, `/clock`, maps, sample map), the launch logs and the sample poses of the world file; the SLAM run's 6th cycle,
cut by the shutdown about 3 s after it started, is not counted.

| Run | Localization | Simulated time to the 5th deposit | Wall-clock time | Path of the rover |
|---|---|---|---|---|
| `mission_slam_full` | SLAM + explore_lite | 311.6 s | 1910 s | 32.2 m |
| `mission_amcl_full` | AMCL + waypoint patrol | 324.6 s | 2035 s | 24.7 m |

### 🧪 4-sample verification

Each localization mode was run once, in Docker, headless (`gui:=false rviz:=false`),
on `mars_full`, until 4 samples were deposited (the run is stopped as soon as the 4th
sample is `EXTRACTED`). Values come from the launch logs; times are wall-clock times.

| Metric | SLAM + explore_lite | AMCL + waypoint patrol |
|---|---|---|
| Samples deposited in their compartment (order) | 4 (red, yellow, blue, blue) | 4 (red, green, blue, blue) |
| Mission cycles (failed) | 4 (0) | 4 (0) |
| Armando goals: succeeded / results received | 3 / 3 (the 4th goal deposited its sample; the run was stopped while Armando returned to HOME) | 3 / 3 (same) |
| Wall-clock duration of a successful Armando goal | 384–423 s | 346–393 s |
| Final image angle after the spin | 0.036–0.050 rad | 0.029–0.050 rad |
| Final sample distance from Armando's base | 0.186–0.210 m | 0.194–0.210 m |
| Failures | none | none |
| Wall-clock time to the 4th deposit | 2403 s | 2288 s |

Every deposit went to the compartment of its colour (red → marker 23, green → 24, blue → 25,
yellow → 26). Both runs ✅ reached 4 deposited samples without any failed cycle.

### 🎬 Videos

First mission cycle of each recorded mission, replayed in Gazebo (about 0.85× real time): the
rover drives to the red sample, Armando picks it and deposits it in the red compartment of the
container, then returns to HOME.

| SLAM + explore_lite | AMCL + waypoint patrol |
|---|---|
| ![SLAM mission: navigation, pick and deposit](media/mission_slam.gif) | ![AMCL mission: navigation, pick and deposit](media/mission_amcl.gif) |

### ✅ Success criteria and metrics

A sample counts as **collected** when it is in the compartment of its own colour and Armando is
back in HOME (`PickPlaceSample` result `success = true`).

| # | Part | Success criterion | Metric | SLAM | AMCL | Met |
|---|---|---|---|---|---|---|
| 1 | Mission | every attempted sample is collected | collected / mission cycles | 5 / 5 | 5 / 6 (blue failed once, collected at its retry) | ✅ 10 / 11 cycles, 10 / 10 attempted samples collected |
| 2 | Mission | every sample of the world is collected | collected / 9 | 5 / 9 | 5 / 9 | ⚪ not measured: runs stopped at 5 |
| 3 | Safety | the base never moves while the arm is out of HOME | time with the base moving (odometry > 0.01 m/s or 0.02 rad/s) and an arm joint > 0.1 rad from HOME | 0 s of 128 s of motion | 0 s of 122 s of motion | ✅ |
| 4 | Recovery | after a failure the arm is in HOME and the sample is retried | failures recovered / failures | – | 1 / 1 | ✅ |
| 5 | Sorting | each sample goes to the compartment of its colour | correct compartment / deposits | 5 / 5 | 5 / 5 | ✅ |
| 6 | Perception (Fra2mo) | sample estimate good enough for Armando's camera to find the sample after the approach | cycles where Armando's camera found the sample | 5 / 5 | 5 / 6 | ✅ 10 / 11 |
| 7 | Perception (registry) | accuracy of the sample estimate (measured, no threshold) | distance between the registry estimate (map frame) and the true sample position | 0.02–0.22 m (includes the SLAM map error) | 0.03–0.09 m | – |
| 8 | Approach: spin | sample centred in Armando's image within 0.05 rad | final angle error | 0.046–0.050 rad | 0.046–0.050 rad | ✅ 10 / 10 |
| 9 | Approach: back-up | sample 0.18–0.21 m from Armando's base | final distance | 0.208–0.210 m | 0.191–0.210 m | ✅ 10 / 10 |
| 10 | Marker vision | compartment located from its ArUco marker | spread of the compartment position over the picks | ≤ 3 mm in x, y; ≤ 5 mm in z (all 10 picks) | | ✅ |
| 11 | Pick and place | Armando's goal ends with success | succeeded / goals, duration | 5 / 5, 30.7–34.5 s | 5 / 5, 29.5–34.8 s | ✅ 10 / 10 |
| 12 | Exploration | map of the arena built while exploring | known area of the arena | 89.0 % when stopped at 314 s | – | ✅ |

Rows 1–5 are the mission, rows 6–12 the sub-systems. While the base was moving, the largest arm
joint change from the HOME pose reached at start-up was 0.058 rad (SLAM) and 0.034 rad (AMCL),
below the 0.1 rad threshold of criterion 3.

🧪 **Dedicated tests**: **complete SLAM exploration** of `mars_full` until
"All frontiers traversed" in 475 s simulated, 96.9 % of the arena known, SLAM error against the
ground truth ≤ 0.08 m (this is the saved map used by AMCL); **sample inside the ring**: entered,
rotated without contact, deposited 0.016 m from the compartment centre; **closed-loop spin**: 8
centrings from initial errors of −0.44…0.48 rad, in 1.2–2.2 s, without overshoot.

### 🖼️ Figures

**Maps and paths:** final map, rover path and samples of the two runs (squares: true sample
positions; crosses: registry estimates).

![Maps, rover paths and samples of the SLAM and AMCL missions](media/results_maps.png)

**Mission timeline:** per cycle, navigation to the approach pose, alignment on Armando's camera,
pick and place. In the AMCL run the first blue attempt failed during the alignment and the sample
was collected at the end.

![Timeline of the mission cycles](media/results_timeline.png)

**Pick and place:** the four steps of Armando from the Gazebo log of the AMCL run (first red
sample), and the duration of each phase for all 10 goals.

![Pick and place sequence in Gazebo](media/pick_sequence.jpg)

![Phases of Armando's pick and place for the 10 goals](media/results_armando_phases.png)

**Cameras:** debug images of the two sample detectors.

![Debug images of the D435 of Fra2mo and of Armando's camera](media/results_cameras.png)

**RViz during the SLAM mission:** map, global and local costmaps, D435 voxels, global plan toward
the next sample, padded footprint, LiDAR scan, exploration frontiers, sample map with labels.

![RViz view of the SLAM mission](media/rviz_mission.jpg)

**SLAM map coverage** during the mission (dashed lines: deposits).

![Known area of the arena during the SLAM mission](media/results_slam_coverage.png)

---

## ⚠️ Known limitations

- **Armando's camera sometimes does not see the sample** after the spin: the cycle fails safely
  and the sample is retried later; the cause has not been identified.
- **Simulation speed:** with the full stack, headless Docker runs reached a
  real-time factor of about 0.16; a 5-sample mission takes about 5 simulated and 32 real minutes.
- **Rocks near the approach pose:** the rotation at the approach goal is left to DWB's
  `ObstacleFootprint` critic; approach failures near large boulders may still occur.
- **Earth gravity:** Martian gravity (3.721 m/s²) would require re-tuning the arm controller and
  the gripper.
- **Grasp:** a Gazebo DetachableJoint attached on contact, not friction.
- **Collision geometry:** Gazebo has no collisions between robot links, so MoveIt alone keeps the
  arm away from the rover body.
