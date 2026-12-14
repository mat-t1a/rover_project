# rover_localization

🤖 **Localization only, with official packages and no code: SLAM (slam_toolbox, live map) or AMCL
(nav2_amcl + nav2_map_server on a saved map).** It publishes no velocity command and starts no
Nav2 server. The two modes are never active together: exactly one node publishes `/map` and the
TF `map → odom`.

| Mode | Nodes | `/map` | Typical use |
|---|---|---|---|
| SLAM | `sync_slam_toolbox_node` | live map, grows while the rover moves | exploration of an unknown world (`rover_exploration`) |
| AMCL | `map_server` + `amcl` + `lifecycle_manager_localization` | saved map | navigation in a known world (mission patrol) |

![Maps of the two recorded missions: live SLAM map (left) and saved map used by AMCL (right)](../media/results_maps.png)

Left: the live SLAM map when the SLAM mission was stopped; right: the saved map `maps/mars_full`
used by AMCL; paths and samples of the two recorded missions on top.

Dependencies: `slam_toolbox`, `nav2_amcl`, `nav2_map_server`, `nav2_lifecycle_manager`,
`nav2_bringup`, `teleop_twist_keyboard`, `rviz2`.

---

## 🗂️ Layout

```text
rover_localization/
├── config/
│   ├── slam_toolbox_params.yaml    slam_toolbox (online synchronous)
│   └── amcl_params.yaml            map_server + amcl
├── launch/
│   ├── slam.launch.py              sync_slam_toolbox_node (+ RViz)
│   └── amcl.launch.py              nav2_bringup localization_launch.py (+ RViz)
├── maps/mars_full.{yaml,pgm}       complete map of the world mars_full
└── rviz/rover_localization.rviz    robot, LiDAR, D435 cloud, map, AMCL particles, plan
```

---

## ⚙️ Configuration

🗺️ **`slam_toolbox_params.yaml`**: the official `mapper_params_online_sync.yaml` with these
changes:

| Key | Value | Why |
|---|---|---|
| `odom_frame`, `map_frame`, `base_frame`, `scan_topic` | `odom`, `map`, `fra2mo_base_footprint`, `/fra2mo/scan` | frames and topic of the rover |
| `minimum_time_interval` | 0.1 s | as in the Robotics Lab class reference |
| `minimum_travel_distance`, `minimum_travel_heading` | 0.25 m, 0.15 rad | a new scan every 0.25 m or 0.15 rad |
| `angle_variance_penalty`, `minimum_angle_penalty` | 0.7, 0.7 | scan matcher more tolerant in angle |
| `coarse_search_angle_offset` | 0.436 rad | wider angular search |

📍 **`amcl_params.yaml`**: the values of the Robotics Lab class reference, with the rover frames
and these changes:

| Key | Value | Why |
|---|---|---|
| `base_frame_id`, `scan_topic` | `fra2mo_base_footprint`, `/fra2mo/scan` | rover frames |
| `set_initial_pose`, `initial_pose` | `true`, (0, 0, 0) | the spawn pose is the origin of the saved map |
| `update_min_d`, `update_min_a` | 0.1 m, 0.1 rad | more frequent filter updates |
| `max_beams` | 120 | more beams per update |
| `sigma_hit`, `z_hit`, `z_rand` | 0.1, 0.8, 0.2 | sensor model tuned on the rover: largest test error from 0.104 to 0.067 m |

🧭 **`maps/mars_full`**: complete exploration of `mars_full` with SLAM + Nav2 + explore_lite until
"All frontiers traversed" (475 s simulated); 96.9 % of the arena known (the rest is the inside of
rocks and walls); SLAM error against the ground truth always ≤ 0.08 m.

---

## 🚀 Launch files

| Launch | Arguments (default) | Starts |
|---|---|---|
| `slam.launch.py` | `slam_params_file` (`config/slam_toolbox_params.yaml`), `use_sim_time` (`true`), `rviz` (`false`) | `sync_slam_toolbox_node` (+ RViz) |
| `amcl.launch.py` | `map` (`maps/mars_full.yaml`), `params_file` (`config/amcl_params.yaml`), `use_sim_time` (`true`), `rviz` (`false`) | `nav2_bringup/localization_launch.py`: `map_server`, `amcl`, `lifecycle_manager_localization` (+ RViz) |

With the simulation already running (`ros2 launch rover_bringup sim.launch.py`):

```bash
ros2 launch rover_localization slam.launch.py rviz:=true
ros2 launch rover_localization amcl.launch.py rviz:=true
ros2 launch rover_localization amcl.launch.py map:=/root/ros2_ws/src/rover_localization/maps/my_map.yaml
```

### 🗺️ Make a new map

Teleop works only without Nav2 (no twist_mux in the image):

```bash
ros2 launch rover_localization slam.launch.py rviz:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/fra2mo/cmd_vel
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/rover_localization/maps/my_map --free 0.196 \
  --ros-args -p use_sim_time:=true
```

✅ **Verified in Gazebo:**
- **`--free 0.196` is required:** with 0.25 the Humble map_server reads unknown cells (pixel 205)
  back as free.
- **slam_toolbox ignores pure rotations:** a new scan needs a translation, so during an in-place
  rotation the pose in `map` follows the odometry, which matches the ground truth in rotation
  thanks to the spherical drive-wheel collisions (`rover_description`).
- **AMCL starts at (0, 0, 0)**, the spawn pose; elsewhere, use "2D Pose Estimate" in RViz.
- **"Localization inactive" in RViz with SLAM** is expected: the Nav2 panel queries
  `lifecycle_manager_localization`, which exists only in AMCL mode.
