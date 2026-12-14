# rover_mission

🤖 **The complete sampling mission of the rover: a Behavior Tree (py_trees, tree file in the BehaviorTree.CPP v4 XML format) for Fra2mo, the
pick-and-place action server of Armando and the sample registry.** `launch/mission.launch.py`
starts the whole project with one command; the package uses the other packages only through
their launch files, topics, services and actions. Results of the two simulated missions (success
criteria, metrics, figures): [`src/README.md` → Results](../README.md#-results).

![RViz view of the SLAM mission](../media/rviz_mission.jpg)

Dependencies:
- Libraries: `py_trees`, `rclpy`, `nav2_msgs`, `nav2_simple_commander`, `srdfdom`, `tf2_ros`,
  `tf2_geometry_msgs`, `tf_transformations`.
- Messages: `vision_msgs`, `aruco_msgs`, `visualization_msgs`, `std_srvs`, `rover_interfaces`.
- Launch-time packages (`exec_depend`): `rover_bringup`, `rover_localization`, `rover_navigation`,
  `rover_exploration`, `rover_perception`, `rover_manipulation`.

---

## 🗂️ Layout

```text
rover_mission/
├── launch/mission.launch.py               the whole project in one launch
├── behavior_trees/mission.xml             mission tree (one cycle per sample, repeated)
├── rover_mission/fra2mo_mission_node.py           tree loader and engine + service BaseStopped
├── rover_mission/mission_nodes.py                tree nodes: one ROS action or service each
├── rover_mission/ros_utils.py                    shared helpers: service call with timeout, pose in another frame (TF2), ArmandoTracker (eye-in-hand detections)
├── rover_mission/armando_pick_place_server.py    action PickPlaceSample + service ArmAtHome (HOME from the SRDF)
├── rover_mission/sample_registry_node.py         deduplication, statuses, sample map
├── setup.py, setup.cfg                           Python package and its three executables
├── config/mission.yaml                    parameters of the three nodes
└── rviz/mission.rviz                      mission view (3D orbit; a top-down 2D view is saved in the Views panel)
```

---

## 🚀 Launch: mission.launch.py

```text
mission.launch.py
├── rover_bringup sim.launch.py                         world mars_full, RViz with rviz/mission.rviz
├── rover_localization slam.launch.py   (localization:=slam)
│   └── rover_exploration explore.launch.py
├── rover_localization amcl.launch.py   (localization:=amcl, map:=…)
├── rover_navigation navigation.launch.py
├── rover_perception samples.launch.py × 2              camera:=armando, camera:=fra2mo
├── rover_perception aruco.launch.py
├── rover_manipulation manipulation.launch.py           move_group, arm_goal, gripper_node
└── sample_registry, armando_pick_place, fra2mo_mission (config/mission.yaml)
```

| Argument | Default | Meaning |
|---|---|---|
| `localization` | `slam` | `slam`: slam_toolbox + explore_lite; `amcl`: AMCL on `map`, no explore_lite, waypoint patrol. Also passed to `fra2mo_mission`. |
| `map` | `rover_localization/maps/mars_full.yaml` | saved map (AMCL only) |
| `mission_params_file` | `config/mission.yaml` | parameters of the three mission nodes |

Launch configurations are global, so the arguments of the included launch files can be given
here too: `gui:=false`, `rviz:=false` of the simulation.

```bash
ros2 launch rover_mission mission.launch.py                       # SLAM + explore_lite
ros2 launch rover_mission mission.launch.py localization:=amcl    # AMCL on maps/mars_full.yaml + patrol
ros2 launch rover_mission mission.launch.py localization:=amcl map:=/path/my_map.yaml \
    mission_params_file:=/path/my_mission.yaml
```

🗺️ **Another map in AMCL mode:** copy `config/mission.yaml` and set
`fra2mo_mission.patrol.waypoints` in the frame of that map; start the rover at the origin of the
map (the AMCL initial pose) or use "2D Pose Estimate" in RViz.

✅ **Expected behaviour:** Gazebo and RViz open and the arm reaches HOME after the controllers
start; SLAM mode: wait for Nav2, initial spin and drive, then exploration; AMCL mode: the patrol
starts once Nav2 is active.

---

## 🧠 Nodes

### 🚙 fra2mo_mission

Runs the tree of `behavior_trees/mission.xml`, ticked every 100 ms, with the ROS node, the TF
buffer and the patrol object on the blackboard; its parameters are declared from
`config/mission.yaml` (`automatically_declare_parameters_from_overrides`); a `MultiThreadedExecutor` runs on its own thread;
`~/base_stopped` is answered from the latest `/fra2mo/odom` speeds in a reentrant callback group,
so it also answers while the tree blocks.

| Interface | Type | Role |
|---|---|---|
| `~/base_stopped` | `rover_interfaces/srv/BaseStopped` | server |
| `/sample_registry/samples` | `rover_interfaces/msg/Sample` | subscribed |
| `/sample_registry/set_status` | `rover_interfaces/srv/SetSampleStatus` | client |
| `/armando_pick_place/arm_at_home` | `rover_interfaces/srv/ArmAtHome` | client |
| `/armando_pick_place/pick_place_sample` | `rover_interfaces/action/PickPlaceSample` | client |
| `/explore/resume` | `std_msgs/Bool` | published (SLAM) |
| `/follow_waypoints`, `/lifecycle_manager_navigation/is_active` | `nav2_msgs/action/FollowWaypoints`, `std_srvs/srv/Trigger` | client (AMCL) |
| `/compute_path_to_pose`, `/navigate_to_pose`, `/spin`, `/backup`, `/drive_on_heading` | `nav2_msgs/action/*` | clients |
| `/global_costmap/get_costmap`, `/global_costmap/published_footprint` | `nav2_msgs/srv/GetCostmap`, `geometry_msgs/PolygonStamped` | client, subscribed |
| `/local_costmap/costmap_raw`, `/local_costmap/published_footprint` | `nav2_msgs/Costmap`, `geometry_msgs/PolygonStamped` | subscribed |
| `/armando_sample_detector/sample` | `vision_msgs/Detection3D` | subscribed (spin, back-up) |
| `/fra2mo/odom` | `nav_msgs/Odometry` | subscribed |
| `/cmd_vel` | `geometry_msgs/Twist` | published (closed-loop spin) |

### 🦾 armando_pick_place

Action server of Armando and HOME check. Each goal runs `execute()` on its own thread; HOME is
read from the SRDF with `srdfdom`; subscriptions, service clients and `~/arm_at_home` share a
reentrant callback group, so they keep running while `execute()` waits. The action server is in
the same reentrant group and needs no mutually exclusive one: the rclpy action server stores a
goal before it answers "accepted", so a result request always finds its goal (the empty-result
race of rclcpp_action in Humble does not apply).

| Interface | Type | Role |
|---|---|---|
| `~/pick_place_sample` | `rover_interfaces/action/PickPlaceSample` | server |
| `~/arm_at_home` | `rover_interfaces/srv/ArmAtHome` | server |
| `/fra2mo_mission/base_stopped` | `rover_interfaces/srv/BaseStopped` | client |
| `/sample_registry/set_status` | `rover_interfaces/srv/SetSampleStatus` | client |
| `/arm_goal/target_pose`, `/arm_goal/named_target` | `geometry_msgs/PoseStamped`, `std_msgs/String` | published |
| `/arm_goal/goal_reached` | `std_msgs/Bool` | subscribed |
| `/armando_gripper_controller/commands` | `std_msgs/Float64MultiArray` | published |
| `/gripper/attached` | `std_msgs/String` | subscribed |
| `/armando_sample_detector/sample` | `vision_msgs/Detection3D` | subscribed |
| `/aruco_marker_publisher/markers` | `aruco_msgs/MarkerArray` | subscribed |
| `/joint_states` | `sensor_msgs/JointState` | subscribed |

### 🗃️ sample_registry

Turns the detections of both cameras into a list of samples. **Deduplication:** detections of
the same colour within `dedup_radius` are one sample, whose pose is their mean in `odom`.
**Publication** after `min_estimates` estimates. **Dropped detections:** those inside the rover
(`rover_box`, samples already in the container) and those of Armando's camera while the arm is
out of HOME (its detector assumes the ground plane, valid only in HOME). **Sample map:** markers
in `odom` with `frame_locked`, so RViz shows them in `map` with the latest `map → odom`.

| Interface | Type | Role |
|---|---|---|
| `/armando_sample_detector/sample`, `/fra2mo_sample_detector/sample` | `vision_msgs/Detection3D` | subscribed |
| `~/samples` | `rover_interfaces/msg/Sample` (`odom`, transient local) | published |
| `~/sample_map` | `visualization_msgs/MarkerArray` (`odom`, transient local) | published: 6 cm cube per sample in its colour, half transparent while `DETECTED`, label "id colour: status" |
| `~/set_status` | `rover_interfaces/srv/SetSampleStatus` | server |
| `/armando_pick_place/arm_at_home` | `rover_interfaces/srv/ArmAtHome` | client |

---

## 🔭 Mission flow

`behavior_trees/mission.xml` is `Repeat` (forever) → `Fallback` → (`Sequence` "cycle", or
`Sleep` 1000 ms if the cycle fails). One cycle:

| Step | Tree node(s) | What happens | On failure |
|---|---|---|---|
| 1 | `ArmAtHome`, `SetExploration enable=true` | **SLAM:** `/explore/resume` true, sent once explore_lite subscribes. **AMCL:** `Patrol` sends the waypoints to `FollowWaypoints`, once `lifecycle_manager_navigation/is_active` is true. | cycle fails, sleep 1 s |
| 2 | `WaitForSample` | Waits for a `DETECTED` sample: never-attempted first, then the least recently attempted. | running until a sample exists |
| 3 | `SetExploration enable=false` | **SLAM:** resume false; explore_lite cancels every `navigate_to_pose` goal. **AMCL:** the `follow_waypoints` goal is cancelled. Then waits `exploration.pause_settle` (2 s) and until no `NavigateToPose` goal is active. Localization and TF keep running. | cycle fails |
| 4 | `ComputeApproachGoal`, or `MarkSample` | Collision-free approach pose (below). If none is feasible, the sample becomes `NOT_EXTRACTED`. | sample stays `DETECTED` (or `NOT_EXTRACTED`) |
| 5a | `ArmAtHome`, `NavigateToGoal` | `NavigateToPose` to the approach pose (odom), container rear facing the sample. | sample stays `DETECTED` |
| 5b–c | `ArmAtHome`, `SpinToSample` | Open loop: Nav2 `Spin` toward the estimate until Armando's camera sees the sample. Closed loop: PID on the image angle, at most 0.3 rad/s, until within 0.05 rad. | sample stays `DETECTED` |
| 5d | `ArmAtHome`, `BackUpToSample` | Pick window 0.18–0.21 m from `armando_base_link`. Too far: `BackUp`, cancelled at the first detection inside the window. Too near: `DriveOnHeading` forward to 0.195 m. At most one correction per direction. | sample stays `DETECTED` |
| 6 | `PickPlaceSample` | Waits up to `stop_timeout` (10 s) for `BaseStopped`, then sends the goal `"Sample pickup initialization"` and logs every phase from the feedback. | sample stays `DETECTED` |
| 7 | `Repeat` | New cycle: `ArmAtHome`, exploration resumed. | – |

Cycles of the two simulated missions (in the AMCL run the first blue attempt failed during the
alignment and the sample was collected at its retry):

![Timeline of the mission cycles](../media/results_timeline.png)

### 📍 Approach pose (`ComputeApproachGoal`)

🎯 **Candidates:** `approach.max_attempts` (10) poses spread evenly around the sample at
`approach.distance` (0.75 m), step 2π / `max_attempts`, in the order 0, +s, −s, +2s, … from the
sample → rover direction; the heading puts the container rear toward the sample (at 0.75 m behind
the base the sample is in the view of Armando's camera in HOME, 0.66–1.04 m).

🚫 **Rejected** (with the padded footprint published by the global costmap,
`/global_costmap/published_footprint`, not duplicated in `mission.yaml`) when:
- the padded footprint touches a lethal or unknown cell (`FootprintCollisionChecker` of `nav2_simple_commander`);
- there is no `ComputePathToPose` path, or it ends farther than `approach.path_tolerance`
  (0.15 m) from it (a centre on inscribed cells has no NavFn path).

The paths are computed one after the other within one tick of the tree (the tree has no
parallel branch). The final rotation at the goal is left to DWB, whose `ObstacleFootprint`
critic checks it (`rover_navigation`).

🏆 **Winner:** the lowest footprint cost (`footprintCostAtPose`), i.e. farthest from obstacles;
ties broken by the shortest path.

### 🔄 Closed-loop spin (`SpinToSample`)

1. **Open loop:** Nav2 `Spin` toward the registry estimate, cancelled as soon as Armando's camera
   (arm in HOME) sees the sample.
2. **Closed loop on Armando's image:** angular speed from a PID with the semantics of `control_toolbox::Pid` (`spin.pid`: P = 1,
   I = D = 0) on the horizontal angle of the sample from the optical axis, limited to
   `spin.max_angular_speed` (0.3 rad/s) and published on `/cmd_vel` (through the collision
   monitor, like Nav2's behaviours). Before every command the footprint is checked on the local
   costmap along the next `spin.simulate_ahead_time` (2 s) of rotation, every
   `spin.rotation_step` (0.1 rad), with the `FootprintCollisionChecker` of `nav2_simple_commander` on `costmap_raw` and the published footprint; on a
   collision the rover stops and the cycle fails. It stops when the sample is within
   `spin.centering_tolerance` (0.05 rad).
3. **Timeout:** if Armando does not see the sample within `backup.detection_timeout` (20 s), the
   cycle fails and the sample stays `DETECTED`.

✅ Verified in Gazebo: 8 centrings from initial errors between −0.44 and 0.48 rad, in 1.2–2.2 s
simulated, without overshoot.

### 📏 Pick window (`BackUpToSample`)

The sample is accepted between `backup.pick_distance` and `pick_distance` + `pick_tolerance`
(0.18–0.21 m) from Armando's base, measured on Armando's detection. Below 0.18 m the sample
reaches the lower edge of the image in HOME and locating it fails (verified at 0.150 m), and the
lower elbow branch of the arm also self-collides.

---

## 🦾 Pick and place (Armando)

| Phase (feedback) | Actions | Failure message |
|---|---|---|
| leaving HOME | `BaseStopped`; gripper open (0.78) | Fra2mo is not standing still |
| locating sample | goal pose → base frame; nearest Armando detection of the colour within `sample_match_radius` (0.10 m) | sample not seen by the camera of Armando |
| locating marker | SRDF pose `marker_view` with the empty gripper; marker of the colour (`marker_ids`); compartment = marker pose + `compartment_offset`, stored in the base frame | marker view not reached / marker not seen |
| grasping | from `marker_view` straight above the sample (+0.06 m) → grasp height (+0.005 m) → gripper −0.08 → wait for attach → lift | grasp motion failed / not attached |
| depositing | above the compartment (+0.06 m) → gripper open → wait for detach → registry `EXTRACTED` | compartment not reached / sample not released |
| returning HOME | gripper 0.7, `named_target home` | HOME not reached |

💡 **Design notes:**

| Note | Detail |
|---|---|
| Marker before the grasp | with a sample in the gripper, fingers and sample hide the neighbouring markers 25 and 26 (verified on the camera image) |
| TCP orientation (`tcpDown`) | TCP down with yaw = azimuth + π/2: the branch of HOME and `marker_view`, camera above the wrist, image upright; the other branch (azimuth − π/2) turns the base by about π and puts the camera below the wrist (verified with URDF forward kinematics at the grasp point and at the four compartments) |
| Arm at rest after the gripper | after every gripper command (`gripper.motion_time`, simulated time) the server waits until every arm joint stays below `rest.velocity` (0.01 rad/s) for `rest.window` (0.3 s simulated): closing or opening makes the torque-controlled wrist oscillate, and without the wait MoveIt planned from a state that then moved by 0.012–0.018 rad and the execution was rejected (`allowed_start_tolerance` 0.01) |
| One motion at a time | through `arm_goal`, one target at a time, waiting for `goal_reached` within the phase timeout; no retry inside a motion |

---

## 🛡️ Safety, failures and recovery

🔒 **Mutual exclusion:**

| Rule | Condition | Where it is enforced |
|---|---|---|
| Fra2mo moves only with the arm in HOME | every arm joint within `home_tolerance` (0.05 rad) of the SRDF `home` | `ArmAtHome` before exploration, navigation, spin and back-up; if it fails or does not answer within 2 s, the cycle fails and the rover does not move |
| Armando leaves HOME only with Fra2mo still | odometry \|v\| ≤ 0.01 m/s and \|ω\| ≤ 0.02 rad/s | `PickPlaceSample` waits for it before sending the goal; Armando checks it again in "leaving HOME" |
| One pick at a time | goal message correct, server not busy | goal callback of the action server; cancel requests are always rejected |
| Armando's camera only in HOME | arm in HOME | the registry drops Armando's detections otherwise |

The checks run when each motion node starts, not during the motion; during a pick nothing moves
Fra2mo, because the Behavior Tree is waiting for the result.

↩️ **Return sequence of Armando** after any failure or timeout past "leaving HOME": (1) if a
sample is attached, the TCP goes back above the grasp point at `release_height` (0.02 m), outside
the container, and the gripper opens (detach); (2) gripper to HOME (0.7); (3) arm to the SRDF
`home`, checked on the joint states; (4) result `success = false`,
`"Sample not deposited, returned HOME"`.

🏷️ **Sample statuses:** `NOT_EXTRACTED` only when no approach pose is feasible, then ignored for
`exclusion_cooldown` (300 s) and a candidate again afterwards; every other failure keeps it
`DETECTED`, and `WaitForSample` retries it after the others, so a sample that always fails never
blocks the mission.

⏱️ **Timeouts** (`armando_pick_place.timeouts`, s): `service` 5 (BaseStopped, SetSampleStatus);
`perception` 20 (sample, marker); `gripper` 10 (attach, detach, arm at rest); `motion` 90. Fra2mo side:
`stop_timeout` 10 s, `backup.detection_timeout` 20 s, the `ArmAtHome` call 2 s.

---

## ⚙️ Configuration (`config/mission.yaml`)

Every key is commented in the file. The main ones:

| Node | Key | Value | Meaning |
|---|---|---|---|
| sample_registry | `dedup_radius` | 0.5 m | same colour within this distance = same sample |
| sample_registry | `min_estimates` | 5 | estimates before a sample is published |
| sample_registry | `exclusion_cooldown` | 300 s | how long a `NOT_EXTRACTED` sample is ignored |
| sample_registry | `rover_box` | [−0.6, 0.17, −0.17, 0.17] | x_min, x_max, y_min, y_max in the base frame: detections inside are dropped |
| sample_registry | `home_only_camera` | `armando` | camera whose detections need the arm in HOME |
| armando_pick_place | `home_tolerance` | 0.05 rad | HOME check |
| armando_pick_place | `approach_height`, `grasp_height`, `deposit_height`, `release_height` | 0.06, 0.005, 0.06, 0.02 m | TCP heights above the sample or compartment centre |
| armando_pick_place | `marker_ids` | red 23, green 24, blue 25, yellow 26 | colour → compartment marker |
| armando_pick_place | `compartment_offset` | [0, −0.0875, −0.027] m | compartment centre in the marker frame |
| armando_pick_place | `gripper.open`, `grasp`, `home`, `motion_time` | 0.78, −0.08, 0.7, 1.0 s | gripper commands |
| fra2mo_mission | `linear_speed_threshold`, `angular_speed_threshold` | 0.01 m/s, 0.02 rad/s | `BaseStopped` |
| fra2mo_mission | `patrol.waypoints` | 19 (x, y, yaw) triplets in `map` | AMCL patrol of `mars_full`: free cells, every sample within 2.3 m of a waypoint |
| fra2mo_mission | `approach.*` | see "Approach pose" | |
| fra2mo_mission | `spin.*` | see "Closed-loop spin" | |
| fra2mo_mission | `backup.pick_distance`, `pick_tolerance`, `speed` | 0.18 m, 0.03 m, 0.03 m/s | pick window and BackUp / DriveOnHeading speed |

🧭 **Frames:** sample poses for control are in `odom`, which is continuous: SLAM loop closures and
AMCL corrections move `map → odom` but not the goal, and over a short approach the odometry drift
is small.

---

## 👀 Monitoring

```bash
ros2 topic echo /sample_registry/samples
ros2 topic echo /armando_pick_place/pick_place_sample/_action/feedback
ros2 service call /armando_pick_place/arm_at_home rover_interfaces/srv/ArmAtHome
ros2 service call /fra2mo_mission/base_stopped rover_interfaces/srv/BaseStopped
ros2 topic echo /follow_waypoints/_action/feedback        # AMCL: current waypoint of the patrol
```
