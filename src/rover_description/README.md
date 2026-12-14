# rover_description

🤖 **Geometric, kinematic and static description of the rover (no compiled code).** One robot made
of **Fra2mo** (differential base with LiDAR and RealSense D435), a rigid **tow hitch**, the
**Container** (passive trailer with a caster wheel, 4 compartments and ArUco markers 23–26) and
**Armando** (4-DoF arm with gripper and eye-in-hand camera).

🎓 **Robots of the Robotics Lab class.** Fra2mo and Armando are the two robots of the Robotics Lab
class reference; reusing them was one of the goals of the project. Here their models are joined,
through the tow hitch and the container, into one URDF; the modelling choices made on top of them
are under [Robot model](#-robot-model).

It provides the URDF/xacro of the whole robot (meshes, textures); the `ros2_control` interfaces
of every joint (`<ros2_control>` blocks with the `gz_ros2_control/GazeboSimSystem` hardware); the
Gazebo sensors (LiDAR, D435, Armando's camera, gripper contact); the SRDF for MoveIt 2
(`srdf/rover.srdf.xacro`, used by [`rover_manipulation`](../rover_manipulation/README.md)); an
RViz configuration and a launch file for static visualization. Controllers, Gazebo plugins,
worlds and the simulation launch are in [`rover_bringup`](../rover_bringup/README.md).

Dependencies (all in the project Docker image): `xacro`, `robot_state_publisher`,
`joint_state_publisher_gui`, `realsense2_description` (D435 model),
`rviz2`.

---

## 🗂️ Layout

```text
rover_description/
├── config/rviz/rover.rviz          RViz configuration (also used by the simulation)
├── launch/rviz.launch.py           xacro → robot_state_publisher + joint_state_publisher_gui + RViz
├── meshes/{fra2mo,armando}/        STL meshes (not_used/: original meshes no longer referenced)
├── models/aruco_marker_23..26/     ArUco textures applied to the container
├── srdf/rover.srdf.xacro           SRDF: planning groups, named states, disabled collision pairs
└── urdf/
    ├── robot.urdf.xacro            complete robot and mounting transforms
    ├── assemblies/                 fra2mo_system, armando_system (sensor resolutions, camera mount)
    ├── components/                 fra2mo, armando, container, tow_hitch: *.urdf / *.ros2_control / *.gazebo.xacro
    ├── sensors/                    LiDAR, D435, Armando's camera: *.urdf / *.gazebo.xacro
    └── common/                     inertia, materials, ros2_control macros
```

---

## 🤖 Robot model

One robot, one TF tree: only Fra2mo publishes odometry (`fra2mo_base_controller`); container and
Armando follow the base through fixed joints; Armando's joints come from `/joint_states`.

```text
odom → fra2mo_base_footprint → fra2mo_base_link → tow_hitch_link → tow_hitch_end_link
     → container_base_link → container_armando_mount_link → armando_base_link → armando_link_1..4
     → armando_wrist / servo_5 → armando_gripper_base_link → armando_tcp_link, armando_camera_link
```

| Frame | Used for |
|---|---|
| `fra2mo_base_footprint` | robot root, z = 0 on the ground; MoveIt planning frame, Armando's targets, Nav2 base frame |
| `armando_base_link` | pick distance and azimuth of a sample |
| `armando_tcp_link` | end effector of `arm_goal`: centre of a 3 cm sample held at the finger tips; z = approach direction, x = closing direction |
| `armando_camera_optical_frame` | ArUco poses, image angle of the sample for the closed-loop spin |
| `fra2mo_camera_depth_optical_frame` | D435 image, depth, camera_info and point cloud |
| `container_compartment_1..4_link`, `container_aruco_23..26_link` | container geometry (the mission measures the compartments through the markers) |

🛠️ **Model choices:**

| Choice | Detail |
|---|---|
| Armando's joints | effort limit 5 N·m (largest gravity torque 1.9 N·m, joint 2 with the arm horizontal); viscous damping 0.05 N·m·s/rad, compensated by `armando_controller`; no Coulomb friction (not in the controller's KDL model) |
| Drive-wheel collisions are spheres | radius 0.035 m instead of cylinders: with cylinders, DART contacts made in-place rotations depend on the absolute heading (every 90° turn ended 0.24 rad off the odometry); with spheres, real rotation over odometry is 1.000; visual meshes, radius and odometry unchanged |
| Rigid tow hitch | size set only by `hitch_length`, `hitch_width`, `hitch_height`, `hitch_mass`, `hitch_z` in `urdf/robot.urdf.xacro` |
| Gripper and TCP | in `armando_gripper_base_link` the fingers extend along +z to their tips at z = 0.058 m and close along x; `armando_tcp_link` at (0, 0.015, 0.043); collision boxes of gripper base and fingers enclose the visual meshes, for MoveIt and the contact sensor |
| No collisions between robot links in Gazebo | MoveIt alone keeps the arm away from the rover body |

---

## 🦾 SRDF for MoveIt 2

`srdf/rover.srdf.xacro` describes the whole rover with the real URDF link and joint names. The
planning frame is the URDF root, `fra2mo_base_footprint`; there is no virtual joint (the base
stands still while the arm moves). Passive joints: the Fra2mo wheels, steering and wheel of the
container caster.

🧩 **Groups:** `armando_arm_position_first` and `armando_arm_orientation_first` are the same chain
`armando_base_link → armando_tcp_link` (`armando_joint_1..4`), one per task priority of
`arm_goal`, because MoveIt binds the IK solver and its parameters to a group (see
`rover_manipulation/config/kinematics.yaml`); `armando_gripper` (`armando_gripper_joint` + the two
mimic fingers) is also the end effector, with parent `armando_gripper_base_link`.

📌 **Named states:**

| State | Values | Meaning |
|---|---|---|
| arm `home` | −90°, −0.391, 0.992, 1.85 rad | transport pose: arm turned to the rear, camera looking at the ground behind the container (optical axis on the ground 0.80 m behind `fra2mo_base_footprint`) |
| arm `marker_view` | 90°, −0.47, 1.43, 1.50 rad | high pose above the container: the camera sees all four markers (1024×768, 2.8 cm markers) |
| gripper `open`, `home`, `closed` | 0.8, 0.7, −0.6 | gripper positions |

Joint 4 in HOME is 1.85 rad instead of the original 1.681: with 1.681 the ground reachable by the
gripper occupied only the last 25 px of the image.

🚫 **Disabled collision pairs:**
- **rover body:** generated with `moveit_setup_assistant collisions_updater` (adjacent, always,
  never in 20000 samples);
- **arm:** from 6000 random arm and gripper configurations checked with `/check_state_validity`:
  adjacent pairs, pairs always or never in contact, and pairs on the two sides of a joint that
  interpenetrate by less than 6 mm around the axis (mesh overlap of the servos, not a real
  collision);
- **arm against body:** only the adjacent pair `armando_base_link`/`armando_link_1`; every other
  arm–body pair is exactly what MoveIt must avoid.

---

## 🎛️ ros2_control interfaces

Declared here; controllers and their YAML files are in `rover_bringup/config/controllers/`.

| Joints | Command interface | State interfaces |
|---|---|---|
| Fra2mo wheels | `velocity` | `position`, `velocity` |
| container caster | none (passive) | `position`, `velocity` |
| `armando_joint_1..4` | `effort` | `position`, `velocity`, `effort` |
| `armando_gripper_joint` (prismatic) | `position` | `position`, `velocity`, `effort` |
| gripper fingers | none (mimic of `armando_gripper_joint`) | `position`, `velocity` |

---

## 📷 Sensors

| Sensor | Settings | Notes |
|---|---|---|
| LiDAR (Fra2mo) | ±176.25°, 7.5° blind sector at the rear (`lidar_blind_angle`) | no part of the robot appears in the scan with the arm in HOME (verified); out of HOME, during manipulation, the arm can appear |
| RealSense D435 (Fra2mo) | 424×240 at 10 Hz, set in `urdf/assemblies/fra2mo_system.urdf.xacro` | images, depth and `camera_info` in `fra2mo_camera_depth_optical_frame`; full resolution slowed the whole simulation; Gazebo's own cloud is not bridged (filled in the link convention but stamped with the optical frame): `/fra2mo/camera/points` is computed by `depth_image_proc` in `rover_bringup` |
| Armando's camera | 1024×768 at 15 Hz, near clip 1 cm, tilted 6° toward the gripper (`armando_camera_tilt`) | fingers at the bottom of the image; 1920×1080 brought the simulation to about 5 % of real time, 640×480 made the front markers too small |
| Gripper contact | palm and fingers | collisions are unnamed in the URDF: a named collision is renamed by the SDF conversion and the sensor would never publish |

🏷️ ArUco markers: 2.8 cm (`aruco_size` in `urdf/components/container/container.urdf.xacro`); the
short walls are 3 cm thick, leaving 1 mm of wall per side as a white border;
`rover_perception/launch/aruco.launch.py` uses `marker_size` 0.028.

---

## 🚀 Launch: static visualization

`launch/rviz.launch.py` shows the model in RViz without a simulator, joints from
`joint_state_publisher_gui`, fixed frame `fra2mo_base_footprint`; `rover_bringup/sim.launch.py`
includes it with `use_jsp:=false`.

```bash
ros2 launch rover_description rviz.launch.py                          # model + joint sliders
```

| Argument | Default | Meaning |
|---|---|---|
| `use_jsp` | `true` | `false`: no joint_state_publisher_gui (joints from another node, e.g. ros2_control) |
| `rviz`, `rviz_config` | `true`, `config/rviz/rover.rviz` | start RViz, its configuration |
| `fixed_frame` | `fra2mo_base_footprint` | RViz fixed frame |
| `use_sim_time` | `false` | use `/clock` |
| `description_package`, `description_file` | `rover_description`, `urdf/robot.urdf.xacro` | xacro file to load; `rover_bringup` passes its simulation description |

🧪 **Checks:**

```bash
xacro $(ros2 pkg prefix rover_description)/share/rover_description/urdf/robot.urdf.xacro > /tmp/rover.urdf
check_urdf /tmp/rover.urdf
ros2 run tf2_ros tf2_echo fra2mo_base_footprint armando_tcp_link      # with rviz.launch.py running
ros2 run tf2_tools view_frames                                        # PDF of the TF tree
```

---

## ⚠️ Known limitations

- Masses and inertias of Armando's links are those of the original model (0.1 kg per link); no
  real data is available to correct them.
- Without an active controller the effort-controlled arm gets no torque and sags by about 0.1 rad
  between spawn and activation; `rover_bringup` brings it to HOME as soon as the controller is
  active.
