# rover_bringup

🤖 **Start-up of the Gazebo Harmonic simulation of the rover:** world and
environment models, the simulation description of the robot (URDF + `gz_ros2_control` and
DetachableJoint plugins), the `ros2_control` controllers, the ROS ↔ Gazebo bridge, the D435 point
cloud and `sim.launch.py`, which starts all of it. The robot model itself (URDF, meshes, sensors,
RViz) is in [`rover_description`](../rover_description/README.md).

![The world mars_full in Gazebo, with the rover at its spawn pose](../media/gazebo_world.jpg)

Dependencies: `rover_description`, `armando_controller`, `realsense2_description`, `xacro`,
`ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`, `depth_image_proc`, `gz_ros2_control` (built
from source in the Docker image), `controller_manager`, `joint_state_broadcaster`,
`diff_drive_controller`, `effort_controllers`, `position_controllers`, `ros2cli` (all from apt
except `gz_ros2_control`).

---

## 🗂️ Layout

```text
rover_bringup/
├── launch/sim.launch.py                    Gazebo + spawn + bridge + D435 cloud + controllers + RViz
├── urdf/
│   ├── rover_gazebo.urdf.xacro             robot.urdf.xacro + gz_ros2_control plugin
│   └── rover_gazebo_samples.urdf.xacro     rover_gazebo + one DetachableJoint per graspable sample
├── config/
│   ├── controllers/rover_controllers.yaml           controller manager (1 kHz), joint_state_broadcaster, base, gripper
│   ├── controllers/armando_effort_controllers.yaml  arm: armando_effort_controller (torques)
│   ├── bridges/rover_bridge.yaml           ros_gz_bridge topics
│   └── graspable_samples.yaml              graspable samples: worlds, model names, link
├── worlds/mars_full.sdf                    the only world (default)
└── models/
    ├── mars_ground/                        smooth 100×100 m plane, Martian soil colour
    ├── mars_rock_field/                    the 9 rocks within 4.5 m of the origin
    ├── mars_ring/                          open ring: inner radius 1.5 m, 0.5 m high, opening about 1.5 m
    ├── mars_boulder_large/, mars_boulder_medium/, mars_rock_slab/   rock primitives
    └── sample_{red,green,blue,yellow}/     graspable samples: 3 cm cubes, 30 g
```

---

## 🌍 World mars_full

| Element | Description |
|---|---|
| Ground | flat, friction 1.0, Earth gravity; spawn at the origin facing +x in a free area of radius ≥ 1.5 m (also the origin of the saved map and the AMCL initial pose) |
| Arena | closed 14×14 m perimeter wall, 0.6 m high, shifted by (−1.2, +1.2) m so rocks and samples sit toward the lower-right corner; closed so that SLAM and frontier exploration can finish |
| Obstacles | all taller than the LiDAR plane (about 0.24 m): rock field of 9 primitive rocks and boulders 0.5–0.7 m high; a polygonal rock; open ring at (−4.5, 4.5), inner radius 1.5 m, opening of about 1.5 m toward the upper-right corner (Fra2mo can enter it and turn on the spot at the approach pose); two 2.5 m rock walls, along x centred at (1.0, 6.6) and along y centred at (−6.6, −1.0) |
| Samples | 9 cubes of 3 cm, 30 g: two per colour (`sample_<colour>_1`, `sample_<colour>_2`) and `sample_green_3` at the centre of the ring; saturated colours, while the ground has hue ≈ 22° and saturation below 0.5, so HSV segmentation also separates red; gripper opening about 2.6–8 cm, compartments about 13×8.5 cm |
| World plugins | Physics (1 ms step), UserCommands, SceneBroadcaster, Sensors (ogre2), Contact |

---

## 🧲 Graspable samples (DetachableJoint)

`config/graspable_samples.yaml` is the single source of the sample names (update it when a sample
is added or renamed in the world):

| Key | Value | Meaning |
|---|---|---|
| `models` | `sample_red_1` … `sample_yellow_2`, `sample_green_3` | model instance names in the world |
| `child_link` | `link` | link of the sample models |

`sim.launch.py` loads `urdf/rover_gazebo_samples.urdf.xacro` (which
reads the YAML with `xacro.load_yaml` and adds one DetachableJoint on the gripper per sample) and
bridges `/armando/gripper/<model>/{attach,detach}` (`std_msgs/Empty`) and
`/armando/gripper/<model>/state` (`std_msgs/String`: `attached` or `detached`). gz-sim 8 creates
these joints already attached: the launch publishes `detach` for every sample right after the
spawn.

---

## 🎛️ Controllers

| Controller | Type | Joints / topics |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | all joints, 250 Hz |
| `fra2mo_base_controller` | DiffDriveController | wheels (velocity); `/fra2mo/cmd_vel` → `/fra2mo/odom` and TF `odom → fra2mo_base_footprint` |
| `armando_effort_controller` | JointGroupEffortController | `armando_joint_1..4`, direct torques; the only arm controller, commanded by [`armando_controller`](../armando_controller/README.md) |
| `armando_gripper_controller` | JointGroupPositionController | `armando_gripper_joint`; the fingers follow as mimic joints |

The controller manager runs at **1000 Hz**, the Gazebo physics rate. As soon as
`armando_effort_controller` is active, `sim.launch.py` starts `armando_controller_node`, which
computes the arm torques and executes MoveIt's `FollowJointTrajectory` goals.

⚠️ **Gripper velocity limits:** `gz_ros2_control` commands the position joint as a velocity
proportional to the error; above the URDF velocity limit DART coasted the joint into its position
limit, where it stuck. The gripper actuator limit is therefore 150 (fingers 150 × 0.01875), and
every gripper step completes in under 0.1 s.

---

## 🌉 Bridge (`config/bridges/rover_bridge.yaml`)

| Topic | Type | Direction |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo → ROS |
| `/fra2mo/scan` | `sensor_msgs/LaserScan` | Gazebo → ROS |
| `/fra2mo/camera/{image_raw, depth/image_raw, camera_info}` | `sensor_msgs/Image`, `CameraInfo` | Gazebo → ROS |
| `/armando/camera/{image_raw, camera_info}` | `sensor_msgs/Image`, `CameraInfo` | Gazebo → ROS |
| `/armando/gripper/contact` | `ros_gz_interfaces/Contacts` | Gazebo → ROS |

Gazebo's D435 point cloud is not bridged (see the D435 notes in `rover_description`):
`/fra2mo/camera/points` comes from `depth_image_proc` `point_cloud_xyz_node`, started by this
launch.

---

## 🚀 Launch: sim.launch.py

```bash
ros2 launch rover_bringup sim.launch.py                          # mars_full with GUI and RViz
ros2 launch rover_bringup sim.launch.py gui:=false rviz:=false   # headless
```

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | Gazebo GUI (`false`: server only) |
| `rviz`, `rviz_config` | `true`, `rover_description/config/rviz/rover.rviz` | RViz |

Start-up sequence (steps chained with `OnProcessExit`): (1) Gazebo (world `mars_full`, robot
spawned at the origin), robot_state_publisher (simulation time) and RViz with fixed frame `odom`,
bridge and `point_cloud_xyz_node`; (2) after the spawn, detach of the samples and one spawner
for `joint_state_broadcaster`, base, gripper and `armando_effort_controller`, in this order;
(3) `armando_controller.launch.py`, which brings the arm to HOME in 5 s.

### 📡 Topics in simulation

| Subsystem | Interfaces |
|---|---|
| Base | `/fra2mo/cmd_vel` (Twist) → `/fra2mo/odom`, TF `odom → fra2mo_base_footprint` |
| Fra2mo sensors | `/fra2mo/scan`; `/fra2mo/camera/{image_raw, depth/image_raw, camera_info}` (424×240, 10 Hz); `/fra2mo/camera/points` |
| Arm | action `/armando_controller/follow_joint_trajectory`; `/armando_effort_controller/commands` |
| Gripper | `/armando_gripper_controller/commands`, `/armando/gripper/contact`, `/armando/gripper/<model>/{attach,detach,state}` |
| Armando's camera | `/armando/camera/image_raw`, `/armando/camera/camera_info` (1024×768, 15 Hz) |
| Robot | `/joint_states`, `/robot_description`, `/tf`, `/tf_static`, `/clock` |

### 🧪 Checks

```bash
ros2 control list_controllers                                # 4 active: broadcaster, base, gripper, arm effort
ros2 topic echo /armando/gripper/sample_red_1/state          # detached
gz topic -e -n 1 -t /stats | grep real_time_factor
# arm: joint trajectory to a pose in 2 s, executed by armando_controller
ros2 action send_goal /armando_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [armando_joint_1, armando_joint_2, armando_joint_3, armando_joint_4], points: [{positions: [0.0, 0.8, 0.6, 0.4], time_from_start: {sec: 2}}]}}"
```

---

## ⚠️ Known limitations

- Samples are grasped through DetachableJoints attached on contact by `gripper_node`
  (`rover_manipulation`): the fingers alone do not guarantee a stable physical grasp.
- Gravity is Earth's; for Martian gravity (3.721 m/s²) set `<gravity>` in the world and re-tune
  the arm controller and the gripper.
- Rocks are primitives (ellipsoids and slabs), not meshes, to keep the simulation light.
